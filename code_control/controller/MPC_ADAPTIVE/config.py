import os
import numpy as np

# -----------------------------
# CONSTANTS & CONFIG
# -----------------------------
MODEL_NAME = "latlon_mpc"
ACADOS_SOLVER_TYPE = "SQP_RTI"
DT = 0.05							# [s] (20 Hz)
N = 40								# Horizon steps
TF = N * DT							# 2.0s Horizon

# Vehicle Limits
WHEELBASE = 2.7
V_MIN, V_MAX = 0.0, 35.0			# m/s
DELTA_MAX = np.deg2rad(35.0)		# [rad]
A_MIN, A_MAX = -6.0, 3.0			# [m/s^2]
DELTA_RATE_MAX = np.deg2rad(120.0)	# [rad/s]

# Paths
THIS_DIR = os.path.dirname(os.path.abspath(__file__))
EXPORT_DIR = os.path.abspath(os.environ.get("DDMPC_SOLVER_DIR", os.path.join(THIS_DIR, "c_generated_code")))
JSON_FILE = os.path.join(EXPORT_DIR, "acados_ocp_latlon.json")

# Dimensions
X_DIM = 4							# [ey, eyaw, v, delta]
U_DIM = 2							# [a, delta_rate]
P_DIM = 1							# [kappa_ref]
COST_DIM = 6
COST_E_DIM = 4

# MPC Weights & Parameters
# --- 1. Horizonte y Curvatura ---
HORIZON_STEPS = 20
K_STRAIGHT = 0.001
K_CURVE = 0.02

# --- 2. Factor de Velocidad ---
SPEED_REF = 8.0
MIN_SPEED_FACTOR = 1.0

# --- 3. Pesos Base (Interpola de Recta -> Curva) ---
# A. Error Lateral (w_ey)
W_EY_STRAIGHT = 30.0
W_EY_CURVE = 50.0

# B. Suavidad de Volante (w_drate)
W_DRATE_STRAIGHT = 100.0
W_DRATE_CURVE = 10.0

# C. Alineación (w_eyaw)
W_EYAW_STRAIGHT = 40.0
W_EYAW_CURVE = 10.0

# D. Penalización de Ángulo de Volante (w_delta)
W_DELTA_STRAIGHT = 10.0
W_DELTA_CURVE = 0.1

# --- 4. Pesos de Aceleración y Velocidad (Dinámica longitudinal) ---
W_V_BASE = 200.0
W_A_BASE = 5.0

# --- 5. Modo Baja Velocidad / Parada ---
STOP_SPEED_THRESHOLD = 0.1
W_V_STOP = 2000.0
W_A_STOP = 500.0
W_EY_STOP = 0.1
W_EYAW_STOP = 1.0
W_DRATE_STOP = 40.0

# --- 6. Multiplicadores para el Coste Terminal (W_e) ---
TERM_MULT_EY = 10.0
TERM_MULT_EYAW = 10.0
TERM_MULT_V = 5.0
