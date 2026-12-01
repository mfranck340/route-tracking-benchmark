#!/usr/bin/env python3
"""
Lateral + Longitudinal MPC
Architecture: Hybrid (Python Generator / Cython Runtime)
"""

import os
import sys
import time
import numpy as np

from . import config as cfg

sys.path.insert(0, os.path.dirname(cfg.EXPORT_DIR))
try:
	from c_generated_code.acados_ocp_solver_pyx import AcadosOcpSolverCython
except ImportError:
	AcadosOcpSolverCython = None


class LatLonMpc:
	def __init__(self, x0=None):
		if AcadosOcpSolverCython is None:
			raise ImportError("Cython solver not found. Compile it with: python -m code_control.controller.MPC_ADAPTIVE.generate_code")
			
		if x0 is None:
			x0 = np.zeros(cfg.X_DIM)
			
		# Initialize Cython Solver
		self.solver = AcadosOcpSolverCython(cfg.MODEL_NAME, cfg.ACADOS_SOLVER_TYPE, cfg.N)
		
		# Internal buffers
		self.x_sol = np.zeros((cfg.N + 1, cfg.X_DIM))
		self.u_sol = np.zeros((cfg.N, cfg.U_DIM))
		self.yref = np.zeros((cfg.N + 1, cfg.COST_DIM))
		self.cost = 0.0
		self.solve_time = 0.0
		
		# Set default weights and reset
		self.set_weights()
		self.reset(x0)

	def reset(self, x0=None):
		if x0 is None:
			x0 = np.zeros(cfg.X_DIM)
			
		# Clear solver state
		for i in range(cfg.N + 1):
			self.solver.set(i, "x", np.zeros(cfg.X_DIM))
			# Set params to zero initially
			if i < cfg.N:
				self.solver.set(i, "p", np.zeros(cfg.P_DIM))

		# Fix initial condition
		self.solver.set(0, "lbx", x0)
		self.solver.set(0, "ubx", x0)
		self.solver.set(0, "x", x0)

		# First solve to warm start
		self.solver.solve()

	def set_weights(self,
		w_ey=150.0,		# Prioridad alta para seguir línea
		w_eyaw=1.0,		# Permite que el coche gire el chasis libremente
		w_v=30.0,		# La velocidad.
		w_a=1,

		# --- ESTABILIDAD DE VOLANTE ---
		w_delta=1.0,	# Mantener bajo.
		w_drate=90.0,	# EQUILIBRIO (Antes 150). 
		
		# --- PESOS FINALES (Terminal cost) ---
		w_ey_e=100.0, w_eyaw_e=5.0, w_v_e=30.0, w_delta_e=1.0):

		W = np.diag([w_ey, w_eyaw, w_v, w_delta, w_a, w_drate])
		W_e = np.diag([w_ey_e, w_eyaw_e, w_v_e, w_delta_e])
		
		for i in range(cfg.N):
			self.solver.cost_set(i, "W", W)
		self.solver.cost_set(cfg.N, "W", W_e)

	def update_weights_by_curvature(self, kappa_ref, current_speed, target_speed):
		# 1. ANALIZAR EL HORIZONTE
		horizon_check = min(cfg.HORIZON_STEPS, len(kappa_ref)) 
		max_kappa = np.max(np.abs(kappa_ref[:horizon_check]))

		# 2. DEFINIR FACTOR DE INTERPOLACIÓN (alpha)
		# Cálculo lineal
		raw_alpha = np.clip(
			(max_kappa - cfg.K_STRAIGHT) / (cfg.K_CURVE - cfg.K_STRAIGHT), 
			0.0, 1.0
		)
		# Raíz cuadrada para que alpha suba rápido al detectar curva.
		alpha = np.sqrt(raw_alpha) 

		# ---------------------------------------------------------
		# 3. DISEÑO DE PESOS
		# ---------------------------------------------------------

		# A. Error Lateral (w_ey)
		speed_factor = max(cfg.MIN_SPEED_FACTOR, current_speed / cfg.SPEED_REF) 
		w_ey = ((1.0 - alpha) * cfg.W_EY_STRAIGHT + alpha * cfg.W_EY_CURVE) * speed_factor

		# B. Suavidad de Volante (w_drate)
		w_drate = (1.0 - alpha) * cfg.W_DRATE_STRAIGHT + alpha * cfg.W_DRATE_CURVE

		# C. Alineación (w_eyaw)
		w_eyaw = (1.0 - alpha) * cfg.W_EYAW_STRAIGHT + alpha * cfg.W_EYAW_CURVE

		# D. Penalización de Ángulo de Volante (w_delta)
		w_delta = (1.0 - alpha) * cfg.W_DELTA_STRAIGHT + alpha * cfg.W_DELTA_CURVE

		# E. Velocidad y Acelerador
		w_v = cfg.W_V_BASE
		w_a = cfg.W_A_BASE

		# Modo baja velocidad / parada
		if target_speed < cfg.STOP_SPEED_THRESHOLD:
			w_v = cfg.W_V_STOP
			w_a = cfg.W_A_STOP 
			w_ey = cfg.W_EY_STOP
			w_eyaw = cfg.W_EYAW_STOP
			w_drate = cfg.W_DRATE_STOP

		# Construir Matrices
		W = np.diag([w_ey, w_eyaw, w_v, w_delta, w_a, w_drate])
		
		# Coste Terminal
		W_e = np.diag([
			w_ey * cfg.TERM_MULT_EY, 
			w_eyaw * cfg.TERM_MULT_EYAW, 
			w_v * cfg.TERM_MULT_V, 
			w_delta
		])

		# 4. APLICAR AL SOLVER
		# (Asumo que 'cfg' viene de otro lado, como la config global del solver)
		for i in range(cfg.N):
			self.solver.cost_set(i, "W", W)
		self.solver.cost_set(cfg.N, "W", W_e)

	def run(self, x0: np.ndarray, kappa_ref: np.ndarray, v_ref: np.ndarray):
		"""
		Main control loop step.
		"""
		x0 = np.ascontiguousarray(x0, dtype=np.float64).flatten()
		
		# 1. Update Initial Condition (RTI)
		self.solver.set(0, "lbx", x0)
		self.solver.set(0, "ubx", x0)
		
		# 2. Update References
		if kappa_ref.shape[0] != cfg.N + 1: kappa_ref = np.resize(kappa_ref, cfg.N + 1)
		if v_ref.shape[0] != cfg.N + 1: v_ref = np.resize(v_ref, cfg.N + 1)

		self.yref[:] = 0.0
		self.yref[:, 2] = v_ref
		
		for i in range(cfg.N):
			self.solver.set(i, "p", np.array([kappa_ref[i]]))
			self.solver.cost_set(i, "yref", self.yref[i])
			
		self.solver.set(cfg.N, "p", np.array([kappa_ref[cfg.N]]))
		self.solver.cost_set(cfg.N, "yref", self.yref[cfg.N][:cfg.COST_E_DIM])

		# 3. Solve
		t0 = time.monotonic()
		status = self.solver.solve()
		self.solve_time = time.monotonic() - t0
		self.cost = self.solver.get_cost()
		
		# 4. Get Solution
		for i in range(cfg.N + 1):
			self.x_sol[i] = self.solver.get(i, "x")
		for i in range(cfg.N):
			self.u_sol[i] = self.solver.get(i, "u")
			
		return status

	def get_carla_control(self):
		# Use first control action
		a_opt = self.u_sol[0, 0]
		# Predict delta at next step for robust steering
		delta_next = self.x_sol[1, 3]
		
		steer = np.clip(delta_next / cfg.DELTA_MAX, -1.0, 1.0)
		
		if a_opt >= 0:
			throttle = np.clip(a_opt / cfg.A_MAX, 0.0, 1.0)
			brake = 0.0
		else:
			throttle = 0.0
			brake = np.clip(abs(a_opt) / abs(cfg.A_MIN), 0.0, 1.0)
			
		return float(steer), float(throttle), float(brake)
