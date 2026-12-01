import carla

def follow_vehicle(world, vehicle):
	spectator = world.get_spectator()
	vehicle_t = vehicle.get_transform()
	current_t = spectator.get_transform()
	
	target_loc = vehicle_t.location + carla.Location(z=45.0)
	blend = 0.2
	new_loc = current_t.location * (1.0 - blend) + target_loc * blend
	
	spectator.set_transform(carla.Transform(
		new_loc, 
		carla.Rotation(pitch=-90.0, yaw=0.0, roll=0.0)
	))
	
def check_finish_conditions(vehicle, end_location, distance):
		# Condición de parada: cerca del final
		veh_location = vehicle.get_transform().location
		dist_to_end = veh_location.distance(end_location)
		if dist_to_end < distance:
			print("🏁 Objetivo alcanzado. Terminando simulación.")
			return False
		else:
			return True