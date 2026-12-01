import math
import carla

from .controller import LQRTrackingController
from .control_types import ControlPose

def define_trajectory(
		waypoints: list[carla.Transform], 
		ego_location: carla.Location,
		ego_rotation: carla.Rotation,
		tracking_controller: LQRTrackingController,
		controller_type: str,
		vmax: float,
		vmin: float
	):
	'''
		It receives waypoints and
		interpolate the trajectory.
		It also generates the velocity profile.
	'''

	# Auxiliar variables
	j = int(1)
	m = len(waypoints)
	max_vel = vmax
	min_vel = vmin
	
	# Control waypoints
	control_waypoints = []

	# Road velocities
	v_road = []

	# 1st Waypoint MUST be the current position
	waypoints[0].location.x = ego_location.x
	waypoints[0].location.y = ego_location.y
	
	# Deprecate nearby points waypoints
	min_dist = 4

	for i in range(m):
		
		dist = math.sqrt((waypoints[i].location.x - waypoints[j-1].location.x)**2 \
					+(waypoints[i].location.y - waypoints[j-1].location.y)**2)

		if dist > min_dist:
			aux_pose = ControlPose()
			aux_pose.x = waypoints[i].location.x
			aux_pose.y = waypoints[i].location.y
			if (i<m-1):
				aux_pose.o = math.atan2(waypoints[i+1].location.y-waypoints[i].location.y, waypoints[i+1].location.x-waypoints[i].location.x)
			control_waypoints.append(aux_pose)
			v_road.append(max_vel)
			j += 1

	# Set initial and final orientation of the trajectory
	for wp in control_waypoints:
		wp.y = -wp.y
		wp.o = -wp.o
	n_segmentos = len(control_waypoints)
	control_waypoints[0].x = ego_location.x
	control_waypoints[0].y = -ego_location.y        
	control_waypoints[0].o = -math.radians(ego_rotation.yaw)
	control_waypoints[n_segmentos-1].o = -math.atan2(control_waypoints[n_segmentos-1].y - control_waypoints[n_segmentos-2].y,\
												control_waypoints[n_segmentos-1].x - control_waypoints[n_segmentos-2].x) 

	if controller_type == "LQR":
		# Interpolate trajectory
		tracking_controller.trajectory_spline_interpolation(control_waypoints)
		# Generate velocity profile
		tracking_controller.velocity_profile_generation(v_road, max_vel, min_vel)
		# Flags
		tracking_controller.spline_generated = True
	else:
		tracking_controller.trajectory(control_waypoints, v_road, max_vel, min_vel)

	tracking_controller.stop_requested = False
