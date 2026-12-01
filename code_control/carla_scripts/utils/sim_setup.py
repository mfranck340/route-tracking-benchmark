import time
import carla
import random
import os
from pathlib import Path
import tempfile

from code_control.carla_scripts.utils.utils_spline import parse_xml_route

def create_client(host, port, timeout=60.0):
	"""Create a client with a writable cache, including numeric Docker UIDs."""
	cache_dir = Path(os.environ.get("DDMPC_CARLA_CACHE_DIR", str(Path(tempfile.gettempdir()) / f"ddmpc-carla-cache-{os.getuid()}")))
	cache_dir.mkdir(parents=True, exist_ok=True)
	client = carla.Client(host, port)
	if not client.set_files_base_folder(str(cache_dir.resolve())):
		raise OSError(f"Could not set CARLA client cache: {cache_dir}")
	client.set_timeout(timeout)
	return client

def connect_to_server(host, port, timeout=60.0):
	client = create_client(host, port, timeout)
	world = client.reload_world()
	print("✅ Conectado al servidor de CARLA.")
	return client, world

def load_map(xml_file, route_id, world, client):
		result = parse_xml_route(xml_file, route_id)
		_, target_town = result

		current_map_name = world.get_map().name.split('/')[-1]
		if target_town and target_town not in current_map_name:
			print(f"⚠️  [CAMBIO DE MAPA] Cargando {target_town}...")
			client.load_world(target_town)
			world = client.get_world()
			time.sleep(2) 
		print("--> Mapa cargado.")
		return world

def spawn_vehicle(world, car_model, location, rotation):
	blueprint_library = world.get_blueprint_library()
	vehicle_bp = blueprint_library.find(car_model)
	
	if vehicle_bp.has_attribute('color'):
		color = random.choice(vehicle_bp.get_attribute('color').recommended_values)
		vehicle_bp.set_attribute('color', color)

	spawn_point = carla.Transform(location, rotation)
	vehicle = world.try_spawn_actor(vehicle_bp, spawn_point)

	if vehicle is None:
		print("❌ Error: No se pudo spawnear el vehículo.")
		exit(1)
	
	print(f"✨ Vehículo creado con ID: {vehicle.id}")
	return vehicle
