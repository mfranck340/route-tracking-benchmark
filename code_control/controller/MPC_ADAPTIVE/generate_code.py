import os
import sys
import shutil
import numpy as np

from casadi import SX, vertcat, sin, tan
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

from . import config as cfg

def gen_latlon_model() -> 'AcadosModel':
	model = AcadosModel()
	model.name = cfg.MODEL_NAME

	# States
	ey = SX.sym("ey")
	eyaw = SX.sym("eyaw")
	v = SX.sym("v")
	delta = SX.sym("delta")
	model.x = vertcat(ey, eyaw, v, delta)

	# --- Define derivative symbols explicitly ---
	ey_dot = SX.sym("ey_dot")
	eyaw_dot = SX.sym("eyaw_dot")
	v_dot = SX.sym("v_dot")
	delta_dot = SX.sym("delta_dot")
	model.xdot = vertcat(ey_dot, eyaw_dot, v_dot, delta_dot)
	# --------------------------------------------

	# Controls
	a = SX.sym("a")
	delta_rate = SX.sym("delta_rate")
	model.u = vertcat(a, delta_rate)

	# Parameters
	kappa_ref = SX.sym("kappa_ref")
	model.p = vertcat(kappa_ref)

	# Dynamics: Kinematic Bicycle (Frenet)
	f_expl = vertcat(
		v * sin(eyaw),
		(v / cfg.WHEELBASE) * tan(delta) - v * kappa_ref,
		a,
		delta_rate
	)

	model.f_expl_expr = f_expl
	model.f_impl_expr = model.xdot - f_expl
	return model

def gen_latlon_ocp() -> 'AcadosOcp':
	ocp = AcadosOcp()
	ocp.model = gen_latlon_model()

	# --- Update N syntax ---
	ocp.solver_options.N_horizon = cfg.N
	ocp.solver_options.tf = cfg.TF
	ocp.solver_options.shooting_nodes = np.linspace(0.0, cfg.TF, cfg.N + 1)

	# --- Initialize parameters to avoid ValueError ---
	ocp.parameter_values = np.zeros(cfg.P_DIM)
	# -------------------------------------------------

	# Cost
	ocp.cost.cost_type = "NONLINEAR_LS"
	ocp.cost.cost_type_e = "NONLINEAR_LS"

	ey, eyaw, v, delta = ocp.model.x[0], ocp.model.x[1], ocp.model.x[2], ocp.model.x[3]
	a, delta_rate = ocp.model.u[0], ocp.model.u[1]

	ocp.model.cost_y_expr = vertcat(ey, eyaw, v, delta, a, delta_rate)
	ocp.model.cost_y_expr_e = vertcat(ey, eyaw, v, delta)

	ocp.cost.yref = np.zeros((cfg.COST_DIM,))
	ocp.cost.yref_e = np.zeros((cfg.COST_E_DIM,))
	ocp.cost.W = np.eye(cfg.COST_DIM)
	ocp.cost.W_e = np.eye(cfg.COST_E_DIM)

	# Constraints
	ocp.constraints.constr_type = "BGH"
	ocp.constraints.idxbx = np.array([2, 3])
	ocp.constraints.lbx = np.array([cfg.V_MIN, -cfg.DELTA_MAX])
	ocp.constraints.ubx = np.array([cfg.V_MAX,  cfg.DELTA_MAX])
	
	# Init constraints
	ocp.constraints.idxbx_0 = np.array([0, 1, 2, 3])
	ocp.constraints.lbx_0 = np.zeros((cfg.X_DIM,))
	ocp.constraints.ubx_0 = np.zeros((cfg.X_DIM,))

	ocp.constraints.idxbu = np.array([0, 1])
	ocp.constraints.lbu = np.array([cfg.A_MIN, -cfg.DELTA_RATE_MAX])
	ocp.constraints.ubu = np.array([cfg.A_MAX,  cfg.DELTA_RATE_MAX])

	# Solver Options
	ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
	ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
	ocp.solver_options.integrator_type = "ERK"
	ocp.solver_options.nlp_solver_type = cfg.ACADOS_SOLVER_TYPE
	ocp.solver_options.qp_solver_iter_max = 1
	ocp.solver_options.qp_solver_cond_N = 5

	# --- Update export syntax ---
	# ocp.code_export_directory = EXPORT_DIR
	ocp.code_gen_options.code_export_directory = cfg.EXPORT_DIR
	ocp.code_gen_options.json_file = cfg.JSON_FILE
	
	return ocp

# ==============================================================================
# MAIN: GENERATION MODE
# ==============================================================================
if __name__ == "__main__":
	print(f"--- Generating & Compiling MPC: {cfg.MODEL_NAME} ---")
	
	# 1. Clean previous build
	if os.path.exists(cfg.EXPORT_DIR):
		print(f"Cleaning {cfg.EXPORT_DIR}...")
		shutil.rmtree(cfg.EXPORT_DIR)
	if os.path.exists(cfg.JSON_FILE):
		os.remove(cfg.JSON_FILE)
		
	os.makedirs(os.path.dirname(cfg.EXPORT_DIR), exist_ok=True)
	# 2. Generate C Code using Standard Python Wrapper
	ocp = gen_latlon_ocp()
	AcadosOcpSolver.generate(ocp)
	
	# 3. Build Cython Extension
	print("Building Cython extension (this might take a moment)...")
	AcadosOcpSolver.build(cfg.EXPORT_DIR, with_cython=True)
	
	print("\nSUCCESS: Cython module compiled.")
	print(f"Location: {cfg.EXPORT_DIR}")
	print("\nYou can now import 'LatLonMpc' in your CARLA script.")
	
	# Test load
	print("\n--- Testing Load ---")
	# Add path to mimic import behavior
	sys.path.insert(0, os.path.dirname(cfg.EXPORT_DIR))
	from c_generated_code.acados_ocp_solver_pyx import AcadosOcpSolverCython
	test_solver = AcadosOcpSolverCython(cfg.MODEL_NAME, cfg.ACADOS_SOLVER_TYPE, cfg.N)
	print("Cython Solver loaded successfully!")
	
