import csv
from pathlib import Path
import math
import time
import carla
import numpy as np

from code_control.carla_scripts.utils.utils_spline import generate_spline_path, draw_comparison
from code_control.carla_scripts.utils.sim_setup import connect_to_server, load_map, spawn_vehicle
from code_control.carla_scripts.utils.sim_tools import follow_vehicle, check_finish_conditions

from code_control.carla_scripts.utils.logger import ExperimentLogger

# -- Decision Nodes --
from code_control.carla_scripts.utils.decision_speed import DecisionStop, DecisionDummy, DecisionDummyV2

# -- Controllers --
# DeePC imports
from code_control.controller.DeePC.controller import DeePCController
from code_control.controller.DeePC.config import N as DPC_N, DT as DPC_DT
from code_control.controller.DeePC.deepc_utils import acc_to_carla, load_and_process_data
from code_control.controller.DeePC import config as cfg

# MPC Adaptive imports
from code_control.controller.MPC_ADAPTIVE.controller import LatLonMpc
from code_control.controller.MPC_ADAPTIVE.config import N as MPC_N, DT as MPC_DT

# LQR imports
from code_control.controller.LQR.controller import LQRTrackingController
from code_control.controller.LQR.utils import define_trajectory

# MPC Standard imports
from code_control.controller.MPC_STANDARD.mpc_tracking_controller import MPCTrackingController

class Simulation:
	
	def __init__(self):
		self.host = 'localhost'
		self.port = 2000
		self.client = None
		self.simulation_async = False

		self.xml_file = "leaderboard/data/routes_training.xml"
		self.sampling_resolution = 1.0

		self.enabled_logging = False
		self.logger = None
		self.path_log = None

		self.world = None
		self.route_id = 0
		self.spline_path = []
		self.spline_coords_np = None
		self.end_location = None
		self.route_progress_index = 0
		self.closest_search_back = 5
		self.closest_search_base_ahead = 25

		self.car_model = 'vehicle.tesla.model3'
		self.vehicle = None
		self.location = None
		self.rotation = None
		self.vmax = 12
		self.vmin = 3.5

		self.controller_type = 'MPC_ADAPTIVE'
		self.mpc_collect_data = False
		self.path_file_collection = 'logs/example.npy'
		self.controller = None
		self.N = None
		self.DT = None
		self.continue_running = True
		self.max_steps = None
		self.control_steps = 0
		self.termination_reason = None

	def _continue_route(self):
		if not check_finish_conditions(self.vehicle, self.end_location, distance=5.0):
			self.termination_reason = "route_complete"
			return False
		if self.max_steps is not None and self.control_steps >= self.max_steps:
			self.termination_reason = "step_limit"
			print(f"Integration step limit reached: {self.control_steps}")
			return False
		self.control_steps += 1
		return True

	def _load_controller(self):
		if self.controller_type == 'MPC_STANDARD':
			self.controller = MPCTrackingController()
			define_trajectory(self.spline_path, self.location, self.rotation, self.controller, self.controller_type, self.vmax, self.vmin)
			self.N = self.controller.N
			self.DT = self.controller.dt
			print("✅ Controlador MPC Estándar cargado.")

		elif self.controller_type == 'MPC_ADAPTIVE':
			self.controller = LatLonMpc()
			self.N = MPC_N
			self.DT = MPC_DT
			print("✅ Controlador MPC Adaptativo cargado.")

		elif self.controller_type == 'DeePC':
			H_matrix = load_and_process_data(cfg.DATA_FILE)
			self.controller = DeePCController(H_matrix)
			self.N = DPC_N
			self.DT = DPC_DT
			print("✅ Controlador DeePC cargado.")

		elif self.controller_type == 'LQR':
			self.controller = LQRTrackingController()
			new_spline = []
			for i, wp in enumerate(self.spline_path):
				if i % 2 == 0:
					new_spline.append(wp)
			define_trajectory(new_spline, self.location, self.rotation, self.controller, self.controller_type, self.vmax, self.vmin)
			self.DT = self.controller.Ts
			self.N = 5
			print("✅ Controlador LQR cargado.")

	def _process_local_waypoints(self, v_current, closest_index):
		# 1. Configuración del horizonte de predicción
		num_steps = self.N + 1 
		
		# Si el coche está parado, miramos un mínimo de 10 metros adelante
		step_distance = max(v_current * self.DT, 0.5) 
		
		horizon_length = self.N * step_distance
		target_s = np.linspace(0, horizon_length, num_steps)

		# 2. Extraer Chunk
		# Estimamos cuántos índices necesitamos
		estimated_indices = int((horizon_length / self.sampling_resolution) * 2.0) + 10
		
		# Índices seguros dentro del array
		start_idx = closest_index
		end_idx = min(start_idx + estimated_indices, len(self.spline_path))
		
		chunk = self.spline_path[start_idx : end_idx]

		# --- CASO DE ERROR: Fin de la ruta o chunk vacío ---
		if len(chunk) < 4:
			# Si quedan pocos puntos, repetimos el último punto para llenar el buffer
			last = self.spline_path[-1]
			local_waypoints_carla = [
				carla.Transform(last.location, last.rotation) for _ in range(num_steps)
			]
			# Curvatura 0 al final
			ref_kappa = np.zeros(num_steps)
			return ref_kappa, local_waypoints_carla[0]

		# 3. Procesar coordenadas del Chunk
		chunk_x = np.array([t.location.x for t in chunk])
		chunk_y = np.array([t.location.y for t in chunk])
		chunk_z = np.array([t.location.z for t in chunk])
		chunk_yaw = np.array([math.radians(t.rotation.yaw) for t in chunk])

		# --- CORRECCIÓN CLAVE: CÁLCULO DE 'S' REAL (Distancia Acumulada) ---
		# Calculamos la distancia euclídea entre punto y punto
		dx = np.diff(chunk_x)
		dy = np.diff(chunk_y)
		dist_steps = np.sqrt(dx**2 + dy**2)
		
		# Creamos el vector S real: [0, dist_0_1, dist_0_2, ...]
		chunk_s = np.concatenate(([0], np.cumsum(dist_steps)))

		# 4. Interpolación (Mapping del espacio real al horizonte del MPC)
		chunk_yaw_unwrapped = np.unwrap(chunk_yaw)
		
		# Calculamos curvatura sobre los datos REALES (d_yaw / d_s)
		chunk_kappa = np.gradient(chunk_yaw_unwrapped, chunk_s)

		# Interpolamos a nuestros puntos objetivo (target_s)
		ref_x = np.interp(target_s, chunk_s, chunk_x)
		ref_y = np.interp(target_s, chunk_s, chunk_y)
		ref_z = np.interp(target_s, chunk_s, chunk_z)
		ref_yaw = np.interp(target_s, chunk_s, chunk_yaw_unwrapped)
		ref_kappa = np.interp(target_s, chunk_s, chunk_kappa)

		# 5. Visualización y Retorno
		if self.simulation_async:
			local_waypoints_carla = []
			for i in range(num_steps):
				loc = carla.Location(x=ref_x[i], y=ref_y[i], z=ref_z[i])
				# Convertimos a grados para CARLA
				rot = carla.Rotation(pitch=0, yaw=math.degrees(ref_yaw[i]), roll=0)
				local_waypoints_carla.append(carla.Transform(loc, rot))

			draw_comparison(self.world, 
							local_waypoints_carla,
							carla.Color(255, 0, 255),
							life_time=0.1,
							wait=False)
		
		return ref_kappa, carla.Transform(carla.Location(x=ref_x[1], y=ref_y[1], z=ref_z[1]),
										   carla.Rotation(pitch=0, yaw=math.degrees(ref_yaw[1]), roll=0))

	def _get_progressive_closest_point(self, vehicle_location, v_current=0.0):
		"""
		Busca el punto cercano solo alrededor del progreso actual de la ruta.
		Evita saltos a otro tramo cuando la ruta cruza o pasa dos veces por la misma zona.
		"""
		if self.spline_coords_np is None or len(self.spline_path) == 0:
			return 0, None

		route_len = len(self.spline_path)
		last_index = min(max(int(self.route_progress_index), 0), route_len - 1)

		step_distance = max(float(v_current) * self.DT, self.sampling_resolution)
		dynamic_ahead = int((step_distance / self.sampling_resolution) * 10.0) + 10
		search_ahead = max(self.closest_search_base_ahead, dynamic_ahead)

		start_idx = max(0, last_index - self.closest_search_back)
		end_idx = min(route_len, last_index + search_ahead + 1)

		veh_pos = np.array([vehicle_location.x, vehicle_location.y])
		local_coords = self.spline_coords_np[start_idx:end_idx]
		distances_sq = np.sum((local_coords - veh_pos) ** 2, axis=1)
		closest_index = start_idx + int(np.argmin(distances_sq))

		# El progreso de la ruta solo avanza. El look-back sirve para medir bien el error
		# si el coche queda un poco por detras, pero no debe rebobinar el tramo activo.
		self.route_progress_index = max(last_index, closest_index)

		return closest_index, self.spline_path[closest_index]

	def _step_current_state(self):
		# Update current state from vehicle
		transform = self.vehicle.get_transform()
		control = self.vehicle.get_control()
		location = transform.location
		velocity = self.vehicle.get_velocity()

		# --Calcular estados básicos--
		wheel_steering = math.radians(control.steer * 30.0)
		v_current = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
		
		# Yaw Rate (Necesario para DeePC)
		angular_vel = self.vehicle.get_angular_velocity()
		yaw_rate = math.radians(angular_vel.z)

		# Calcular el punto mas cercano sin saltar a otra pasada de la ruta
		closest_index, _ = self._get_progressive_closest_point(location, v_current)
		
		curvatura_local, closest_transform = self._process_local_waypoints(v_current, closest_index)
		
		# --- CÁLCULO DE ERRORES (CRÍTICO: HACER SIEMPRE) ---
		# 1. Heading Error (Yaw Error)
		yaw_vehicle = math.radians(transform.rotation.yaw)
		yaw_path = math.radians(closest_transform.rotation.yaw)
		yaw_error = yaw_vehicle - yaw_path
		# Normalizar a rango [-pi, pi]
		yaw_error = (yaw_error + math.pi) % (2 * math.pi) - math.pi

		# 2. Lateral Error
		dx = location.x - closest_transform.location.x
		dy = location.y - closest_transform.location.y
		# Proyección cross product para signo correcto
		cross_prod = math.cos(yaw_path) * dy - math.sin(yaw_path) * dx
		lateral_error = cross_prod 

		# --- RETORNO SEGÚN CONTROLADOR ---
		if self.controller_type == 'MPC_ADAPTIVE':
			# Estado MPC: [lat, yaw_err, vel, steer]
			return curvatura_local, np.array([lateral_error, yaw_error, v_current, wheel_steering])
			
		else:  # DeePC
			# Estado DeePC (4 VARS): [Vel, YawRate, LatError, HeadError]
			return curvatura_local, np.array([v_current, yaw_rate, lateral_error, yaw_error])

	def _step_current_state_logger(self):
		# Update current state from vehicle
		transform = self.vehicle.get_transform()
		control = self.vehicle.get_control()
		location = transform.location
		velocity = self.vehicle.get_velocity()

		# -- Calcular estados básicos --
		wheel_steering = math.radians(control.steer * 30.0)
		v_current = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)

		# Yaw Rate (Necesario para DeePC y métricas)
		angular_vel = self.vehicle.get_angular_velocity()
		yaw_rate = math.radians(angular_vel.z)

		# Calcular el punto mas cercano sin saltar a otra pasada de la ruta
		closest_index, _ = self._get_progressive_closest_point(location, v_current)

		# OJO: tu _process_local_waypoints devuelve ref_kappa y un Transform “de referencia” (ref_x[1])
		curvatura_local, ref_transform = self._process_local_waypoints(v_current, closest_index)

		# --- CÁLCULO DE ERRORES ---
		yaw_vehicle = math.radians(transform.rotation.yaw)
		yaw_ref = math.radians(ref_transform.rotation.yaw)

		# Heading error (wrap [-pi, pi])
		yaw_error = yaw_vehicle - yaw_ref
		yaw_error = (yaw_error + math.pi) % (2 * math.pi) - math.pi

		# CTE (lateral error) con signo usando cross product
		dx = location.x - ref_transform.location.x
		dy = location.y - ref_transform.location.y
		cross_prod = math.cos(yaw_ref) * dy - math.sin(yaw_ref) * dx
		lateral_error = cross_prod  # == CTE con signo

		# --- Paquetes para el logger ---
		ref = {
			"x_ref": ref_transform.location.x,
			"y_ref": ref_transform.location.y,
			"yaw_ref": yaw_ref,  # rad
		}

		errs = {
			"cte": lateral_error,
			"heading_error": yaw_error,
			"v_current": v_current,
			"yaw_rate": yaw_rate,
			"wheel_steering": wheel_steering,
			"kappa_ref": curvatura_local[0]
		}

		# --- Estado para el controlador (mantienes lo que ya usas) ---
		if self.controller_type == 'MPC_ADAPTIVE':
			# Estado MPC: [lat, yaw_err, vel, steer]
			x_state = np.array([lateral_error, yaw_error, v_current, wheel_steering])
		else:
			# Estado DeePC (4 vars): [Vel, YawRate, LatError, HeadError]
			x_state = np.array([v_current, yaw_rate, lateral_error, yaw_error])

		# ✅ Nuevo retorno unificado
		return curvatura_local, x_state, ref, errs

	def _set_synchronous_mode(self, synchronous=True):
		if synchronous:
			# Configurar modo síncrono
			settings = self.world.get_settings()
			settings.synchronous_mode = True
			settings.fixed_delta_seconds = self.DT
			self.world.apply_settings(settings)
		else:
			# Desactivar modo síncrono
			settings = self.world.get_settings()
			settings.synchronous_mode = False
			settings.fixed_delta_seconds = None
			self.world.apply_settings(settings)
			time.sleep(0.5)

	def _load_route(self):
		self.spline_path = generate_spline_path(self.xml_file, 
												self.route_id, 
												self.world, 
												self.sampling_resolution)
		self.spline_coords_np = np.array([[t.location.x, t.location.y] for t in self.spline_path])
		self.route_progress_index = 0
		draw_comparison(self.world, 
						self.spline_path,
						carla.Color(0, 255, 255))

		self.location = carla.Location(x=self.spline_path[0].location.x,
										y=self.spline_path[0].location.y,
										z=self.spline_path[0].location.z + 0.5)
		self.rotation = carla.Rotation(pitch=self.spline_path[0].rotation.pitch,
										yaw=self.spline_path[0].rotation.yaw,
										roll=self.spline_path[0].rotation.roll)
		self.end_location = self.spline_path[-1].location

		# Save spline coords in csv
		output_dir = Path(self.path_log) if self.enabled_logging else Path(self.path_file_collection).parent
		output_dir.mkdir(parents=True, exist_ok=True)
		spline_csv_path = output_dir / f"spline_route_{self.route_id}.csv"
		with open(spline_csv_path, "w") as f:
			w = csv.writer(f)
			w.writerow(["x_ref", "y_ref"])
			for t in self.spline_path:
				w.writerow([t.location.x, t.location.y])

	def _load_logger(self):
		if self.enabled_logging:
			self.logger = ExperimentLogger(
				vehicle=self.vehicle,
				world=self.world,
				dt=self.DT,
				out_csv_path=f"{self.path_log}/log_route{self.route_id}_{self.controller_type}_{self.vmin}_{self.vmax}.csv",
				metadata={
					"car_model": self.car_model,
					"town": self.world.get_map().name,
					"route_id": self.route_id,
					"controller_type": self.controller_type,
				}
			)
			print("✅ Logger habilitado.")
		else:
			print("⚠️ Logger deshabilitado.")

	def setup(self):
		print(f"Conectando a {self.host}:{self.port}...")
		self.client, self.world = connect_to_server(self.host, self.port)

		print("Cargando mapa...")
		self.world = load_map(self.xml_file, self.route_id, self.world, self.client)

		print("Generando ruta...")
		self._load_route()

		print("Cargando controlador...")
		self._load_controller()

		print("Spawneando vehículo...")
		self.vehicle = spawn_vehicle(self.world, self.car_model, self.location, self.rotation)
		follow_vehicle(self.world, self.vehicle)

		self._load_logger()

	# ==============================================================================
	#  LOOPS
	# ==============================================================================

	def _loop_mpc_data_collection_new(self, decision_node):
		"""
		Genera datos de entrenamiento ALINEADOS CAUSALMENTE.
		Guarda: [Acc_aplicada_en_k-1, Steer_aplicada_en_k-1, Estado_resultante_en_k...]
		"""
		print("🔴 RECOLECCIÓN DATOS DEEPC (ALINEACIÓN CORREGIDA)...")
		# --- CONFIGURACIÓN ---
		target_v = 5.6
		v_ref = np.full(self.N + 1, target_v)
		kappa_ref = np.zeros(self.N + 1)

		# Parametros de Ruido y Gating
		hold_time = 0.35 
		hold_steps = max(1, int(round(hold_time / self.DT)))
		step_counter = 0
		warmup_time = 1.0
		warmup_steps = max(1, int(round(warmup_time / self.DT)))
		steer_sigma_base = 0.015
		acc_sigma_base   = 0.25
		max_noise_steer = np.deg2rad(4.0)
		max_noise_acc = 0.6
		lat_soft, lat_hard = 0.20, 0.55
		head_soft, head_hard = 0.08, 0.20
		max_clean_steer_for_noise = np.deg2rad(4.0)
		max_abs_kappa_for_noise = 0.05
		add_measurement_noise = True
		vel_meas_sigma = 0.03
		yaw_rate_meas_sigma = 0.01
		lat_error_meas_sigma = 0.03
		head_error_meas_sigma = 0.01

		noise_steer = 0.0
		noise_acc   = 0.0
		noise_steer_target = 0.0
		noise_acc_target   = 0.0
		alpha_filter = 0.4

		data_collection = []
		
		# BUFFER DE INPUT ANTERIOR (Para alinear causalidad)
		last_u_acc = None
		last_u_steer = None

		Ts = self.DT
		next_time = time.perf_counter()

		while self._continue_route():
			if not self.simulation_async:
				now = time.perf_counter()
				if now < next_time:
					time.sleep(next_time - now)

			# --- A. OBTENER ESTADO ACTUAL (y_k) ---
			kappa_ref, x_current = self._step_current_state()
			
			y_vel = x_current[2]
			y_lat_error = x_current[0]
			y_head_error = x_current[1]
			ang_vel = self.vehicle.get_angular_velocity()
			y_yaw_rate = math.radians(ang_vel.z)
			y_clean = np.array([y_vel, y_yaw_rate, y_lat_error, y_head_error], dtype=np.float32)

			if add_measurement_noise:
				measurement_noise = np.array(
					[
						np.random.normal(0.0, vel_meas_sigma),
						np.random.normal(0.0, yaw_rate_meas_sigma),
						np.random.normal(0.0, lat_error_meas_sigma),
						np.random.normal(0.0, head_error_meas_sigma),
					],
					dtype=np.float32,
				)
				y_measured = y_clean + measurement_noise
			else:
				y_measured = y_clean

			# --- B. GUARDAR DATO (PAR: Input Anterior -> Estado Actual) ---
			# Solo guardamos si tenemos un input previo que provocó este estado
			if last_u_acc is not None:
				# Canonical DeePC format: [acc, steer, velocity, yaw_rate, lat_error, heading_error].
				row = [last_u_acc, last_u_steer, *y_measured.tolist()]
				#print(f"Step:{step_counter} | REC: ACC:{last_u_acc:+.2f} | STEER(rad):{last_u_steer:+.3f} -> Vel:{y_vel:.2f} | YawRate:{y_yaw_rate:+.3f} | LatErr:{y_lat_error:+.3f} | HeadErr:{y_head_error:+.3f}")
				data_collection.append(row)

			# --- C. CALCULAR SIGUIENTE ACCIÓN (u_k) ---
			safe_speed = decision_node.get_target_speed(kappa_ref, x_current[0])
			# if abs(y_lat_error) > 0.5:
			# 	safe_speed = 10.0
			
			v_ref.fill(safe_speed)
			self.controller.update_weights_by_curvature(kappa_ref, y_vel, safe_speed)
			self.controller.run(x0=x_current, kappa_ref=kappa_ref, v_ref=v_ref)

			u_acc_clean = float(self.controller.u_sol[0, 0]) 
			u_steer_clean = float(self.controller.x_sol[1, 3]) 

			# --- D. INYECTAR RUIDO ---
			# Ruido de actuación conservador: suficiente para excitar el sistema,
			# pero se apaga cuando el vehículo ya está corrigiendo o entrando en curva.
			# Gating calculation
			abs_lat = abs(y_lat_error)
			abs_head = abs(y_head_error)
			if abs_lat >= lat_hard:
				g_lat = 0.0
			elif abs_lat <= lat_soft: 
				g_lat = 1.0
			else: 
				g_lat = 1.0 - (abs_lat - lat_soft) / (lat_hard - lat_soft)

			if abs_head >= head_hard:
				g_head = 0.0
			elif abs_head <= head_soft:
				g_head = 1.0
			else:
				g_head = 1.0 - (abs_head - head_soft) / (head_hard - head_soft)
			g_factor = min(g_lat, g_head)
			
			if abs(u_steer_clean) > max_clean_steer_for_noise:
				g_factor = 0.0
			if np.max(np.abs(kappa_ref)) > max_abs_kappa_for_noise:
				g_factor = 0.0
			if step_counter < warmup_steps:
				g_factor = 0.0

			if step_counter % hold_steps == 0:
				noise_steer_target = np.random.normal(0.0, steer_sigma_base) * g_factor
				noise_acc_target = np.random.normal(0.0, acc_sigma_base) * (0.3 + 0.7 * g_factor)

			noise_steer = (1.0 - alpha_filter) * noise_steer + alpha_filter * noise_steer_target
			noise_acc = (1.0 - alpha_filter) * noise_acc + alpha_filter * noise_acc_target
			noise_steer = np.clip(noise_steer, -max_noise_steer, max_noise_steer)
			noise_acc = np.clip(noise_acc, -max_noise_acc, max_noise_acc)

			# INPUT FINAL A APLICAR
			u_acc_final = np.clip(u_acc_clean + noise_acc, -6.0, 3.0)
			u_steer_final = np.clip(u_steer_clean + noise_steer, -np.deg2rad(35.0), np.deg2rad(35.0))

			# --- E. APLICAR ACCIÓN ---
			steer_norm, throttle, brake = acc_to_carla(u_acc_final, u_steer_final)
			self.vehicle.apply_control(carla.VehicleControl(
				steer=float(steer_norm), throttle=float(throttle), brake=float(brake)
			))

			# --- F. ACTUALIZAR BUFFER PARA EL SIGUIENTE CICLO ---
			last_u_acc = u_acc_final
			last_u_steer = u_steer_final

			if self.simulation_async:
				trasform_aux = self.vehicle.get_transform()
				print(
					f"TGT:{safe_speed:.1f} ACT:{y_vel:.1f} | "
					f"PosX:{trasform_aux.location.x:.2f} PosY:{trasform_aux.location.y:.2f} Yaw:{trasform_aux.rotation.yaw:.1f} | "
					f"Acc:{u_acc_final:.2f} Throttle:{throttle:.2f} Brake:{brake:.2f} Steer(rad):{u_steer_final:.3f} | "
					f"Lat:{y_lat_error:+.3f} Head:{y_head_error:+.3f} | G:{g_factor:.2f}"
				)

				self.world.tick()
			else:
				next_time += Ts
				t1 = time.perf_counter()
				if t1 > next_time: next_time = t1
			follow_vehicle(self.world, self.vehicle)
			step_counter += 1

		# Guardado final
		data_matrix = np.array(data_collection)
		if len(data_matrix) > 20: data_matrix = data_matrix[20:] 
		
		filename = self.path_file_collection
		print(f"\n💾 Guardando dataset ALINEADO ({data_matrix.shape})...")
		np.save(filename, data_matrix)
		print(f"✅ Guardado en: {filename}.")
    

	def _loop_mpc_adaptive(self, decision_node):
		# Configuraciones iniciales del controlador
		target_v = 20
		v_ref = np.full(self.N + 1, target_v)
		kappa_ref = np.zeros(self.N + 1)
		x_current = np.array([0.0, 0.0, 0.0, 0.0])

		Ts = self.DT
		next = time.perf_counter()

		aux = []

		# ---- buffers métricas longitudinales (correctas) ----
		prev_t_sim = None
		prev_v_lon = None
		prev_a_lon = None

		while self._continue_route():
			if not self.simulation_async:
				now = time.perf_counter()
				if now < next:
					time.sleep(next - now)

			# ==========================================================
			# A) Estado actual (pre-tick) para MPC
			# ==========================================================
			if not self.enabled_logging:
				kappa_ref, x_current = self._step_current_state()
				ref = errs = None
			else:
				kappa_ref, x_current, ref, errs = self._step_current_state_logger()

			# Estado MPC: [lat, yaw_err, vel, steer]
			current_velocity = float(x_current[2])

			# ==========================================================
			# B) Objetivo
			# ==========================================================
			target_speed = float(decision_node.get_target_speed(kappa_ref, float(x_current[0])))
			v_ref.fill(target_speed)

			self.controller.update_weights_by_curvature(kappa_ref, current_velocity, target_speed)

			# ==========================================================
			# C) MPC solve
			# ==========================================================
			t0 = time.perf_counter()
			self.controller.run(x0=x_current, kappa_ref=kappa_ref, v_ref=v_ref)
			compute_ms = (time.perf_counter() - t0) * 1000.0

			steer, throttle, brake = self.controller.get_carla_control()

			# ==========================================================
			# D) Aplicar control
			# ==========================================================
			self.vehicle.apply_control(carla.VehicleControl(
				steer=float(steer),
				throttle=float(throttle),
				brake=float(brake)
			))

			# ==========================================================
			# E) Tick + cámara (estado post-tick)
			# ==========================================================
			if self.simulation_async:
				transform_aux = self.vehicle.get_transform()
				print(
					f"TGT:{target_speed:.1f} ACT:{current_velocity:.1f} | "
					f"PosX:{transform_aux.location.x:.2f} PosY:{transform_aux.location.y:.2f} Yaw:{transform_aux.rotation.yaw:.1f} | "
					f"Steer:{steer:+.3f} Throttle:{throttle:.2f} Brake:{brake:.2f}"
				)
				self.world.tick()
			else:
				# OJO: si estás en síncrono, también deberías tickear aquí.
				# Si tu proyecto usa siempre simulation_async=True, puedes ignorarlo.
				# Si NO, descomenta:
				# self.world.tick()
				next += Ts
				t1 = time.perf_counter()
				if t1 > next:
					next = t1

			follow_vehicle(self.world, self.vehicle)

			# ==========================================================
			# F) MÉTRICAS LONGITUDINALES (post-tick, correctas)
			# ==========================================================
			# Tiempo de simulación (mejor que Ts fijo)
			if self.world is not None:
				snap = self.world.get_snapshot()
				t_sim = float(snap.timestamp.elapsed_seconds)
			else:
				t_sim = time.perf_counter()

			vel = self.vehicle.get_velocity()
			tf = self.vehicle.get_transform()

			yaw = math.radians(tf.rotation.yaw)
			v_lon = math.cos(yaw) * float(vel.x) + math.sin(yaw) * float(vel.y)

			a_lon = None
			j_lon = None

			if prev_t_sim is not None:
				dt_eff = t_sim - prev_t_sim
				# fallback defensivo (si por algún bug se repite el snapshot)
				if dt_eff < 1e-6:
					dt_eff = Ts

				a_lon = (v_lon - prev_v_lon) / dt_eff
				if prev_a_lon is not None:
					j_lon = (a_lon - prev_a_lon) / dt_eff

			prev_t_sim = t_sim
			prev_v_lon = v_lon
			prev_a_lon = a_lon

			aux.append((v_lon, a_lon, j_lon))

			print(
				f"v_lon: {v_lon:.2f} m/s | "
				f"acc_lon: {(a_lon if a_lon is not None else float('nan')):.2f} m/s² | "
				f"jerk_lon: {(j_lon if j_lon is not None else float('nan')):.2f} m/s³"
			)

			# ==========================================================
			# G) Logging (post-tick, alineado)
			# ==========================================================
			if self.enabled_logging:
				# recalcula ref/errs post-tick para que coincidan con el estado que loguea el logger
				_, _, ref_post, errs_post = self._step_current_state_logger()

				self.logger.log_step(
					ref=ref_post,
					errs=errs_post,
					v_ref=target_speed,
					steer=float(steer),
					throttle=float(throttle),
					brake=float(brake),
					compute_ms=compute_ms,
					steer_rad=None,
					acc_cmd=None
				)

		# ==========================================================
		# Métricas finales de aux (evitar None)
		# ==========================================================
		v_lon_list = [x[0] for x in aux if x[0] is not None]
		acc_lon_list = [x[1] for x in aux if x[1] is not None]
		jerk_lon_list = [x[2] for x in aux if x[2] is not None]

		print(f"📊 Métricas de conducción (v_lon, acc_lon, jerk_lon):")
		if v_lon_list:
			print(f"  - v_lon: min={min(v_lon_list):.2f}, max={max(v_lon_list):.2f}, avg={sum(v_lon_list)/len(v_lon_list):.2f}")
		if acc_lon_list:
			print(f"  - acc_lon: min={min(acc_lon_list):.2f}, max={max(acc_lon_list):.2f}, avg={sum(acc_lon_list)/len(acc_lon_list):.2f}")
		if jerk_lon_list:
			print(f"  - jerk_lon: min={min(jerk_lon_list):.2f}, max={max(jerk_lon_list):.2f}, avg={sum(jerk_lon_list)/len(jerk_lon_list):.2f}")

	def _loop_deepc(self, decision_node):
		print("🚀 Preparando DeePC (Modo Producción - CARLA)...")
		kappa_init, initial_state = self._step_current_state()
		
		# Historial (Pasado)
		u_past = np.zeros((cfg.T_INI, cfg.m))
		y_past = np.tile(initial_state, (cfg.T_INI, 1))

		last_applied_acc = 0.0
		last_applied_steer = 0.0
		v_ref = np.zeros(self.N, dtype=float)

		Ts = self.DT
		next_time = time.perf_counter()

		print("🟢 DeePC ACTIVO. Bucle iniciado.")

		while self._continue_route():
			if not self.simulation_async:
				now = time.perf_counter()
				if now < next_time:
					time.sleep(next_time - now)

			# --- A. MEDICIÓN ---
			if not self.enabled_logging:
				kappa_measured, measurement = self._step_current_state()
			else:
				kappa_measured, measurement, ref, errs = self._step_current_state_logger()
			current_speed = measurement[0]

			# Actualizar memoria FIFO
			u_past = np.roll(u_past, -1, axis=0)
			y_past = np.roll(y_past, -1, axis=0)
			u_past[-1, :] = [last_applied_acc, last_applied_steer]
			y_past[-1, :] = measurement

			# --- B. REFERENCIAS ---
			desired_speed = decision_node.get_target_speed(kappa_measured, measurement[2])
			v_ref.fill(desired_speed)
			
			if len(kappa_measured) >= self.N:
				kappa_ref_N = kappa_measured[:self.N]
			else:
				kappa_ref_N = np.pad(kappa_measured, (0, self.N - len(kappa_measured)))

			# --- C. CONTROLADOR ---
			info = {}
			compute_ms = float("nan")
			try:
				t0= time.perf_counter()
				steer_rad, acc, info = self.controller.run(
					u_ini=u_past,
					y_ini=y_past,
					v_ref_N=v_ref,
					kappa_ref_N=kappa_ref_N
				)
				compute_ms = (time.perf_counter() - t0) * 1000.0
				status_msg = "OK"
			except Exception as e:
				print(f"❌ Error DeePC: {e}")
				acc = -1.0
				steer_rad = 0.0
				status_msg = "ERR"

			# ========================================================
			# D. LOGICA DE KICKSTART (ARRANQUE FORZADO)
			# ========================================================
			# Si queremos ir a > 1 m/s pero estamos a < 0.5 m/s, forzamos gas.
			# Esto saca al DeePC del "pozo" de velocidad cero.
			# forced_kick = False
			# if desired_speed > 1.0 and current_speed < 0.5:
			# 	# Si el DeePC no está acelerando lo suficiente, le ayudamos
			# 	if acc < 0.5: 
			# 		acc = 1.5  # Empujón suave
			# 		forced_kick = True
			# 		status_msg = "KICK"

			# ========================================================
			# E. APLICACIÓN
			# ========================================================
			last_applied_acc = float(acc)
			last_applied_steer = float(steer_rad)

			# Mapeo a CARLA
			steer_carla, throttle, brake = acc_to_carla(acc_cmd=last_applied_acc, steer_rad=last_applied_steer)

			# Compensación de Fricción Estática (Deadzone)
			# A veces 0.1 de throttle no mueve el coche por la física de Unreal Engine
			# if last_applied_acc > 0.1 and throttle < 0.3:
			# 	throttle = 0.3

			self.vehicle.apply_control(carla.VehicleControl(
				steer=float(steer_carla),
				throttle=float(throttle),
				brake=float(brake)
			))

			if self.simulation_async:
				trasform_aux = self.vehicle.get_transform()
				print(
					f"[{status_msg}] TGT:{desired_speed:.1f} ACT:{current_speed:.1f} | "
					f"PosX:{trasform_aux.location.x:.2f} PosY:{trasform_aux.location.y:.2f} Yaw:{trasform_aux.rotation.yaw:.1f} | "
					f"AccCmd:{last_applied_acc:.2f} Throttle:{throttle:.2f} Brake:{brake:.2f} Steer(rad):{steer_carla:.3f} | "
					f"Lat:{measurement[2]:+.3f} Head:{measurement[3]:+.3f} || Info: {info}"
				)
				self.world.tick()
			else:
				next_time += Ts
				t1 = time.perf_counter()
				if t1 > next_time:
					next_time = t1
			follow_vehicle(self.world, self.vehicle)

			if self.enabled_logging:
				_, _, ref, errs = self._step_current_state_logger()
				self.logger.log_step(
					ref=ref,
					errs=errs,
					v_ref=desired_speed,
					steer=float(steer_carla),
					throttle=throttle,
					brake=brake,
					compute_ms=compute_ms,
					steer_rad=float(last_applied_steer),
					acc_cmd=float(last_applied_acc)
				)


	def _loop_lqr(self, decision_node):

		error_sum = 0
		Kp = 0.5
		Ki = 0.1
		speed_cmd = 0

		Ts = self.DT
		next = time.perf_counter()

		while self._continue_route():
			if not self.simulation_async:
				now = time.perf_counter()
				if now < next:
					time.sleep(next - now)

			current_transform = self.vehicle.get_transform()
			current_velocity = self.vehicle.get_velocity()
			# A) ACTUALIZA estado desde tu simulador/sensores
			self.controller.car_pose.x = current_transform.location.x
			self.controller.car_pose.y = -current_transform.location.y
			self.controller.car_pose.o = -math.radians(current_transform.rotation.yaw)
			self.controller.actual_speed = math.sqrt(current_velocity.x**2 + current_velocity.y**2 + current_velocity.z**2)
			speed_cmd = self.controller.cmd_vel.v

			if self.enabled_logging:
				_, _, ref, errs = self._step_current_state_logger()

			# # B) Ejecuta control
			t0 = time.perf_counter()
			self.controller.control_move()
			compute_ms = (time.perf_counter() - t0) * 1000.0

			error_speed = speed_cmd - self.controller.actual_speed
			error_sum += (error_speed*Ki)

			if (error_sum > 0.5):
				error_sum = 0.5
			if (error_sum < -0.5):
				error_sum = -0.5

			# Obtener outputs
			throttle = (error_speed*Kp) + error_sum
			brake = 0
			if (throttle < 0):
				brake = 1
				throttle = 0
			if (throttle > 1):
				throttle = 1
			if (speed_cmd == 0):
				self.error_sum = 0
				brake = 1
			steer = float(np.clip(self.controller.cmd_vel.w, -1.0, 1.0))

			# Aplicar controles al vehículo
			self.vehicle.apply_control(carla.VehicleControl(
				steer=steer,
				throttle=throttle,
				brake=brake
			))

			if self.simulation_async:
				print(
					f"x:{self.controller.car_pose.x:.2f} y:{self.controller.car_pose.y:.2f} yaw:{self.controller.car_pose.o:.1f} | "
					f"STEER: {steer:.3f} THROTTLE: {throttle:.3f} BRAKE: {brake:.3f} |"
					f"SPD_CMD: {speed_cmd:.2f} SPD_ACT: {self.controller.actual_speed:.2f}"
					)
				self.world.tick()
			else:
				next += Ts
				t1 = time.perf_counter()
				if t1 > next:
					next = t1
			follow_vehicle(self.world, self.vehicle)

			if self.enabled_logging:
				_, _, ref, errs = self._step_current_state_logger()
				self.logger.log_step(
					ref=ref,
					errs=errs,
					v_ref=speed_cmd,
					steer=steer,
					throttle=throttle,
					brake=brake,
					compute_ms=compute_ms,
					steer_rad=None,
					acc_cmd=None
				)

	def _loop_mpc_standard(self, decision_node):
		error_sum = 0
		Kp = 0.5
		Ki = 0.1
		speed_cmd = 0

		Ts = self.DT
		next = time.perf_counter()

		while self._continue_route():
			if not self.simulation_async:
				now = time.perf_counter()
				if now < next:
					time.sleep(next - now)

			current_transform = self.vehicle.get_transform()
			current_velocity = self.vehicle.get_velocity()
			# A) ACTUALIZA estado desde tu simulador/sensores
			self.controller.car_pose.x = current_transform.location.x
			self.controller.car_pose.y = -current_transform.location.y
			self.controller.car_pose.o = -math.radians(current_transform.rotation.yaw)
			self.controller.actual_speed = math.sqrt(current_velocity.x**2 + current_velocity.y**2 + current_velocity.z**2)
			speed_cmd = self.controller.cmd_vel.v

			if self.enabled_logging:
				_, _, ref, errs = self._step_current_state_logger()
			
			# B) Ejecuta control
			t0 = time.perf_counter()
			self.controller.control_move()
			compute_ms = (time.perf_counter() - t0) * 1000.0

			error_speed = speed_cmd - self.controller.actual_speed
			error_sum += (error_speed*Ki)

			if (error_sum > 0.5):
				error_sum = 0.5
			if (error_sum < -0.5):
				error_sum = -0.5

			# Obtener outputs
			throttle = (error_speed*Kp) + error_sum
			brake = 0
			if (throttle < 0):
				brake = 1
				throttle = 0
			if (throttle > 1):
				throttle = 1
			if (speed_cmd == 0):
				self.error_sum = 0
				brake = 1
			steer = float(np.clip(self.controller.cmd_vel.w, -1.0, 1.0))

			# Aplicar controles al vehículo
			self.vehicle.apply_control(carla.VehicleControl(
				steer=steer,
				throttle=throttle,
				brake=brake
			))

			if self.simulation_async:
				print(
					f"x:{self.controller.car_pose.x:.2f} y:{self.controller.car_pose.y:.2f} yaw:{self.controller.car_pose.o:.1f} | "
					f"STEER: {steer:.3f} THROTTLE: {throttle:.3f} BRAKE: {brake:.3f} | "
					f"SPD_CMD: {speed_cmd:.2f} SPD_ACT: {self.controller.actual_speed:.2f}"
					)
				self.world.tick()
			else:
				next += Ts
				t1 = time.perf_counter()
				if t1 > next:
					next = t1
			follow_vehicle(self.world, self.vehicle)

			if self.enabled_logging:
				_, _, ref, errs = self._step_current_state_logger()
				self.logger.log_step(
					ref=ref,
					errs=errs,
					v_ref=speed_cmd,
					steer=steer,
					throttle=throttle,
					brake=brake,
					compute_ms=compute_ms,
					steer_rad=None,
					acc_cmd=None
				)

	def run(self):
		print("Simulación en ejecución...")
		decision_node = DecisionDummyV2(
			min_speed_kmh=self.vmin * 3.6,
			max_speed_kmh=self.vmax * 3.6
		)

		if self.simulation_async:
			self._set_synchronous_mode(synchronous=True)

		# Ejecutar el bucle correspondiente
		if self.controller_type == 'MPC_STANDARD':
			print("Iniciando bucle MPC Estándar...")
			self._loop_mpc_standard(decision_node)
		elif self.controller_type == 'MPC_ADAPTIVE':
			if self.mpc_collect_data:
				self._loop_mpc_data_collection_new(decision_node)
			else:
				print("Iniciando bucle MPC Adaptativo...")
				self._loop_mpc_adaptive(decision_node)
		elif self.controller_type == 'DeePC':
			print("Iniciando bucle DeePC...")
			self._loop_deepc(decision_node)
		elif self.controller_type == 'LQR':
			print("Iniciando bucle LQR...")
			self._loop_lqr(decision_node)

