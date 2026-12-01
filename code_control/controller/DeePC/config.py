import os
import numpy as np

# --- PATHS ---
THIS_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_FILE = os.path.abspath(os.path.join(THIS_DIR, "../../../dataset/deepc-data/offline_data_mpc_route16_20hz_dinamicVel.npy"))

# --- DIMENSIONS ---
m = 2  # Inputs: [accel, steer]
p = 4  # Outputs: [velocity, yaw_rate, lat_error, heading_error]

# --- DEEPC HORIZONS ---
DT = 0.05
N = 40
T_INI = 20
L = N + T_INI

# --- VEHICLE LIMITS ---
V_MAX = 35.0
DELTA_MAX = np.deg2rad(35.0)
A_MIN, A_MAX = -6.0, 3.0

# --- WEIGHTS (COST FUNCTION) ---
Q_VEL = 100.0
Q_YAW = 10.0
Q_LAT = 2000.0
Q_HEAD = 5000.0

# Weights for inputs (u)
R_ACC = 0.1
R_STEER = 0.1

# Regularization weights
LAMBDA_INI = 1000.0
LAMBDA_G = 100.0
