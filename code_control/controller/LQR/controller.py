from .control_types import ControlPose, ControlVel
from .spline_utils import n_spline

import numpy as np
import copy
from typing import List
from math import fabs, atan2, sin, cos, pi, sqrt

def dlqr(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray, n_it: int = 30) -> np.ndarray:
  """
  Discrete-time Linear Quadratic Regulator.
  
  Args:
    A: System matrix
    B: Control matrix
    Q: State cost matrix
    R: Control cost matrix
    n_it: Number of iterations for convergence
    
  Returns:
    K_inf: Optimal feedback gain matrix
  """
  # 1. Calculate de Ricatti equation solution
  
  # 1.1 We give an initial value for P_inf
  P_inf = 3.5*np.eye(Q.shape[1])
  K_inf = 3.5*np.ones(R.shape[1])
  # 1.2 We iterate n_it times until we get an acceptable value of P_inf
  for _ in range(n_it):
    K_inf = -np.linalg.inv(np.transpose(B)@P_inf@B + R)@np.transpose(B)@P_inf@A
    P_inf = np.transpose(A)@P_inf@A + np.transpose(A)@P_inf@B@K_inf + Q

  return K_inf

def generate_vel_profile(coefs: List, v_road: List, vmax: float, vmin: float, rc_max: float = 20) -> List:
    '''
    Input:
        · coefs: List of tuples defining the polynomials.
        · v_road: Road speed.
        · vmax: Maximum speed.
        · vmin: Minimum speed.

    Output:
        · vel_profile: List of tuples defining the velocity profile.
    '''
  
    # Variables
    rc_profile = []
    vel_profile = []

    # Curvature radius
    rc, rc_min = 1, 1

    # Segment
    tramos = len(coefs)

    # Curvature profile calculation
    for i in range(tramos):

        rc_sum = 0
        num_it = 0
        u = 0.01

        while u <= 1:
            der1_x = (3*coefs[i][3]*u**2) + (2*coefs[i][2]*u) + coefs[i][1]
            der1_y = (3*coefs[i][7]*u**2) + (2*coefs[i][6]*u) + coefs[i][5]
            der1   = der1_y/der1_x
            der2_x = (6*coefs[i][3]*u) + (2*coefs[i][2])
            der2_y = (6*coefs[i][7]*u) + (2*coefs[i][6])
            der2   = (der2_y*der1_x - der2_x*der1_y)/(der1_x**3)
            der2   = fabs(der2)

            if der2 < 0.001: rc = rc_max
            else:
                aux = 1+der1**2
                rc  = sqrt(aux**3)
                rc  = rc/der2
            
            if rc < rc_min: rc_min = rc
            elif rc > rc_max: rc = rc_max

            num_it += 1
            u += 0.01
            rc_sum += rc

        rc_sum = rc_sum/num_it
        rc_profile.append(rc_sum)

    # Velocity profile calculation
    for i in range(tramos):
        vel = (min(v_road[i], vmax) * rc_profile[i]) / rc_max
        vel = max(vmin, vel) 
        vel_profile.append(vel)

    return vel_profile

def get_velocity_command(vel_profile: List, car_pose) -> float:
    '''
    Input:
        · vel_profile: List of tuples defining the velocity profile.
        · car_pose: Rbs2_ControlPose -> We need current u value and segment from spline
    Output:
        · vel_command: Velocity command
    '''

    if car_pose.u > 0.5:
        vel_command = (
            vel_profile[car_pose.tramo]
            +(car_pose.u-0.5)*(vel_profile[car_pose.tramo+1]-vel_profile[car_pose.tramo])
        )
    else:
        vel_command = (
            vel_profile[car_pose.tramo-1]
            +(car_pose.u+0.5)*(vel_profile[car_pose.tramo]-vel_profile[car_pose.tramo-1])
        )
    
    return vel_command

class LQRTrackingController:
    
    def __init__(self):

        # Sample time
        self.Ts = 0.05

        # Spline coeffs
        self.spline_coeffs = []

        # Velocity profile
        self.vel_profile = []

        # Time delay and velocity evolution
        self.n_ret_vel = 8
        self.evol_vel  = [[0] * self.n_ret_vel for _ in range(2)]
        
        # Mechanical parameters
        self.max_steer_angle    = 1.22
        self.dist_wheels        = 1.8
        self.rc_max             = 20

        # Error and reference
        self.de = 0
        self.oe = 0
        self.lateral_ref = 0

        # LQR Model Matrices
        self.A              = np.zeros((2,2))
        self.B              = np.zeros((2,1))
        self.state_vector   = np.zeros((2,1))
        self.K              = np.zeros((1,2))

        # LQR Weighting Matrices
        self.Q = np.array([[1,0],
                           [0,1]])
        self.R = np.eye(1)

        # Useful flags
        self.spline_generated   = False
        self.stop_requested     = True

        # Poses needed for control
        self.car_pose       = ControlPose()
        self.pose_d         = ControlPose()
        self.future_pose    = ControlPose() 
        self.u_ant          = 0

        # Velocity command
        self.cmd_vel  = ControlVel()

        # Actual Velocity
        self.actual_speed = 0

    def reset(self):

        # Flags
        self.spline_generated   = False
        self.stop_requested     = True

        # Poses needed for control 
        self.car_pose.u         = 0
        self.car_pose.tramo     = 0
        self.pose_d             = copy.copy(self.car_pose)
        self.future_pose        = copy.copy(self.car_pose)
        self.u_ant              = 0

        # Velocity command
        self.cmd_vel.v          = 0
        self.cmd_vel.w          = 0

        # Error and reference
        self.de = 0
        self.oe = 0
        self.lateral_ref = 0

    def trajectory_spline_interpolation(self, control_waypoints):
        self.reset()
        self.spline_coeffs.clear()
        self.spline_coeffs = n_spline(control_waypoints, 0.01)

    def velocity_profile_generation(self, v_road, vmax, vmin):
        if len(self.spline_coeffs) > 0:
            self.vel_profile = generate_vel_profile(self.spline_coeffs, v_road, vmax, vmin)

    def sol_ecn(self, coef, u_ant):
        '''
            Solver method of equations of degree three in order
            to obtain the parameter 'u'.
        '''

        # Auxiliar variables
        j = 0
        p, p1   = 100, 100
        n = len(coef)-1
        x = copy.copy(u_ant) + 0.1
        emax = 0.0001

        while fabs(p) > emax and j<100:
            p = coef[n]*x+coef[n-1]
            p1 = coef[n]

            for i in range(n-2, -1, -1):
                p1  = p+p1*x
                p   = coef[i]+p*x
        
            if fabs(p) > emax:
                x -= p/p1

            j += 1
        
        if x<0:
            p = 1
            j = 0
            x += 0.2

            while fabs(p) > emax and j<100:
                p = coef[n]*x+coef[n-1]
                p1 = coef[n]

                for i in range(n-2, -1, -1):
                    p1  = p+p1*x
                    p   = coef[i]+p*x
            
                if fabs(p) > emax:
                    x -= p/p1

                j += 1

        return x
    
    def limit_ang(self, ang) -> float:
        '''
            Method to limit the angle between -pi and pi
        '''
        new_ang = copy.copy(ang)

        while new_ang > pi:
            new_ang -= 2*pi
        while new_ang < -pi:
            new_ang += 2*pi

        return new_ang

    def calc_setpoint(self):
        '''
            Method to update de desired pose for a new timestamp
        '''

        # Does the spline exist? If not return
        if not self.spline_coeffs:
            return
        
        # Get the current polynomial
        coef = []
        act_coeffs = copy.copy(self.spline_coeffs[self.car_pose.tramo])
        act_pose   = copy.copy(self.car_pose)

        coef.append(act_coeffs[0]*act_coeffs[1] -
                    act_pose.x*act_coeffs[1] +
                    act_coeffs[4]*act_coeffs[5] -
                    act_pose.y*act_coeffs[5])
        
        coef.append(act_coeffs[1]**2 -
                    2*act_pose.x*act_coeffs[2] +
                    2*act_coeffs[0]*act_coeffs[2] +
                    act_coeffs[5]**2 -
                    2*act_pose.y*act_coeffs[6] +
                    2*act_coeffs[4]*act_coeffs[6])
        
        coef.append((3*act_coeffs[2]*act_coeffs[1])-
                    (3*act_pose.x*act_coeffs[3])+(3*act_coeffs[0]*act_coeffs[3])+
                    (3*act_coeffs[5]*act_coeffs[6])-(3*act_pose.y*act_coeffs[7])+(
                        3*act_coeffs[4]*act_coeffs[7]))
        
        coef.append((2*act_coeffs[2]*act_coeffs[2])+
                    (4*act_coeffs[1]*act_coeffs[3])+
                    (2*act_coeffs[6]*act_coeffs[6])+(
                        4*act_coeffs[5]*act_coeffs[7]))
        
        coef.append((5*act_coeffs[2]*act_coeffs[3])+
                    (5*act_coeffs[6]*act_coeffs[7]))
        
        coef.append((3*act_coeffs[3]*act_coeffs[3])+
                    (3*act_coeffs[7]*act_coeffs[7]))
        
        # Get new u
        u = self.sol_ecn(coef, self.u_ant)
        self.u_ant = copy.copy(u)
        
        if self.car_pose.tramo == 0 and u < 0:
            self.car_pose.u = 0
            
        self.car_pose.u = u
        
        # Get desired pose
        self.pose_d.x =     act_coeffs[0] + act_coeffs[1]*self.car_pose.u + \
                            act_coeffs[2]*self.car_pose.u**2 + \
                            act_coeffs[3]*self.car_pose.u**3
        
        self.pose_d.y =    act_coeffs[4] + act_coeffs[5]*self.car_pose.u + \
                            act_coeffs[6]*self.car_pose.u**2 + \
                            act_coeffs[7]*self.car_pose.u**3
        
        self.pose_d.o = atan2(act_coeffs[5] + 2*act_coeffs[6]*self.car_pose.u + \
                            3*act_coeffs[7]*self.car_pose.u**2, \
                            act_coeffs[1] + 2*act_coeffs[2]*self.car_pose.u + \
                            3*act_coeffs[3]*self.car_pose.u**2)
        
        if fabs(self.limit_ang(self.pose_d.o - self.car_pose.o)) > pi/2:
            self.pose_d.o = self.limit_ang(self.pose_d.o + pi)
        
        # Check change of segment
        if self.car_pose.u > 1:
            self.u_ant = 0
            self.car_pose.u = 0
            self.car_pose.tramo += 1

            self.calc_setpoint()
    
    def control_move(self):
        
        # Propagation of the pose
        self.future_pose = copy.copy(self.car_pose)
        for i in range(self.n_ret_vel):
            self.future_pose.x = self.car_pose.x + self.evol_vel[0][i] * cos(self.car_pose.o) * self.Ts
            self.future_pose.y = self.car_pose.y + self.evol_vel[0][i] * sin(self.car_pose.o) * self.Ts
            self.future_pose.o = self.car_pose.o + self.evol_vel[1][i] * self.Ts        

        # Get setpoint
        self.calc_setpoint()

        # Update errors
        de = float((self.future_pose.y-self.pose_d.y)*cos(self.pose_d.o)-(self.future_pose.x-self.pose_d.x)*sin(self.pose_d.o))
        oe = float(self.limit_ang(self.future_pose.o-self.pose_d.o))
        self.state_vector = np.array([[de],
                                      [oe]])

        # Velocity profiler -> Linear velocity command
        self.cmd_vel.v = get_velocity_command(self.vel_profile, self.car_pose)

        # LQR control -> Angular velocity command
        self.A = np.array([[1, self.cmd_vel.v*self.Ts],
                           [0, 1]])
        
        self.B = np.array([[(self.cmd_vel.v*self.Ts**2)/(2*self.dist_wheels)],
                          [(self.cmd_vel.v*self.Ts)/(self.dist_wheels)]])
        
        self.K = dlqr(self.A, self.B, self.Q, self.R)

        if not self.stop_requested:

            self.cmd_vel.w = float(-self.K.dot(self.state_vector)/self.max_steer_angle)

            if self.cmd_vel.w > self.max_steer_angle:
                self.cmd_vel.w = 1
            elif self.cmd_vel.w < -self.max_steer_angle:
                self.cmd_vel.w = -1

        else:
            self.cmd_vel.w = 0
            self.cmd_vel.v = 0

        # Update pose propagation for next step
        for i in range(1, self.n_ret_vel):
            self.evol_vel[0][i-1] = self.evol_vel[0][i]
            self.evol_vel[1][i-1] = self.evol_vel[1][i]        

        self.evol_vel[0][self.n_ret_vel-1] = self.cmd_vel.v
        self.evol_vel[1][self.n_ret_vel-1] = self.cmd_vel.w
