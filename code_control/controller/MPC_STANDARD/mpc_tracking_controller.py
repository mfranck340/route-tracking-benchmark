import numpy as np
import math
import casadi as ca

from .control_types import ControlPose, ControlVel
from ..LQR.controller import generate_vel_profile
from ..LQR.spline_utils import n_spline

class MPCTrackingController:
    def __init__(self):
        self.current_index = 0
        self.L = 2.875
        self.dt = 0.05
        self.N = 5
        self.ay_max = 4.0
        self.a_min = -1
        self.a_max = 1

        self.speed_profile = []
        self.waypoints = []
        self.spline_coeffs = []
        # Poses needed for control
        self.car_pose=ControlPose()
        # Velocity command
        self.cmd_vel  = ControlVel()
        # Actual Velocity
        self.actual_speed = 0

        self.stop_requested = True
        
    def trajectory(self, control_waypoints, v_road, v_max, v_min):
        self.waypoints=control_waypoints
        self.spline_coeffs = n_spline(control_waypoints, 0.01)
        self.speed_profile = generate_vel_profile(self.spline_coeffs, v_road, v_max, v_min)
        self.reset()
        
    def compute_speed_profile(self, v_max):
        speed_profile = []
        for i in range(len(self.waypoints) - 1):
            if i == 0:
                angle_change = 0
            else:
                yaw1 = math.radians(self.waypoints[i - 1].o)
                yaw2 = math.radians(self.waypoints[i].o)
                angle_change = abs(self.normalize_angle(yaw2 - yaw1))
            if angle_change > math.radians(10):
                speed_profile.append(v_max/2)
            else:
                speed_profile.append(v_max)
        speed_profile.append(speed_profile[-1])
        return speed_profile

    def reset(self):
        nx = 4
        nu = 2
        x = ca.SX.sym('x')
        y = ca.SX.sym('y')
        yaw = ca.SX.sym('yaw')
        v = ca.SX.sym('v')
        states = ca.vertcat(x, y, yaw, v)
        delta = ca.SX.sym('delta')
        a = ca.SX.sym('a')
        controls = ca.vertcat(delta, a)
        rhs = ca.vertcat(
            v * ca.cos(yaw),
            v * ca.sin(yaw),
            v / self.L * ca.tan(delta),
            a
        )
        self.f = ca.Function('f', [states, controls], [rhs])
        U = ca.SX.sym('U', nu, self.N)
        X = ca.SX.sym('X', nx, self.N + 1)
        P = ca.SX.sym('P', nx + self.N * 4)
        X[:, 0] = P[0:nx]
        for t in range(self.N):
            st = X[:, t]
            con = U[:, t]
            f_value = self.f(st, con)
            st_next = st + self.dt * f_value
            X[:, t + 1] = st_next
        cost = 0
        Q = ca.diag([5, 10, 10, 1]) 
        R = ca.diag([10, 0.5])
        for t in range(self.N):
            ref = P[nx + t * 4:nx + (t + 1) * 4]
            state_error = ca.vertcat(
                X[0, t] - ref[0],
                X[1, t] - ref[1],
                self.normalize_angle(X[2, t] - ref[2]),
                X[3, t] - ref[3]
            )
            cost += ca.mtimes([state_error.T, Q, state_error])
            cost += ca.mtimes([U[:, t].T, R, U[:, t]])
        OPT_variables = U.reshape((-1, 1))
        nlp_prob = {'f': cost, 'x': OPT_variables, 'p': P}
        opts = {'ipopt.print_level': 0, 'print_time': 0}
        self.solver = ca.nlpsol('solver', 'ipopt', nlp_prob, opts)
        self.X = X
        self.U = U
        self.P = P

    def normalize_angle(self, angle):
        return angle - 2 * ca.pi * ca.floor((angle + ca.pi) / (2 * ca.pi))

    def control_move(self):
        x=self.car_pose.x
        y=self.car_pose.y
        yaw=self.car_pose.o
        actual_speed = self.actual_speed

        min_dist = float('inf')
        best_index = self.current_index
        search_range = 10 

        for i in range(self.current_index, min(self.current_index + search_range, len(self.waypoints))):
            wp_x = self.waypoints[i].x
            wp_y = self.waypoints[i].y
            dist = math.hypot(wp_x - x, wp_y - y)
            if dist < min_dist:
                min_dist = dist
                best_index = i

        self.current_index = best_index

        if self.current_index > len(self.waypoints) - self.N:
            self.cmd_vel.w = 0.0
            self.cmd_vel.v = 0.0
            self.stop_requested = True
            return

        ref_traj = []
        for i in range(self.N):
            idx = min(self.current_index + i, len(self.waypoints) - 1)
            wp = self.waypoints[idx]
            v_ref = self.speed_profile[idx]
            ref_traj.extend([wp.x, -wp.y, -wp.o, v_ref])
        
        p = np.concatenate((np.array([x, -y, -yaw, actual_speed]), np.array(ref_traj)))
        lbx = [-0.5, self.a_min] * self.N
        ubx = [0.5, self.a_max] * self.N
        res = self.solver(x0=[0.0, 0.0] * self.N, lbx=lbx, ubx=ubx, p=p)

        u = res['x'].full().flatten()
        steer = float(u[0])

        v_ref = self.speed_profile[self.current_index]
        if res['x'] is None:
            self.cmd_vel.w = 0.0
            self.cmd_vel.v = 0.0
        else:
            self.cmd_vel.w = steer
            self.cmd_vel.v = v_ref

