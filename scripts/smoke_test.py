#!/usr/bin/env python3
"""Exercise all four controller backends without connecting to a CARLA server."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import numpy as np
from code_control.controller.DeePC import config as dcfg
from code_control.controller.DeePC.controller import DeePCController
from code_control.controller.DeePC.deepc_utils import acc_to_carla, load_and_process_data
from code_control.controller.LQR.controller import dlqr
from code_control.controller.MPC_STANDARD.control_types import ControlPose
from code_control.controller.MPC_STANDARD.mpc_tracking_controller import MPCTrackingController
from code_control.controller.MPC_ADAPTIVE import config as mcfg
from code_control.controller.MPC_ADAPTIVE.controller import LatLonMpc


class ControllerSmokeTests(unittest.TestCase):
    def test_carla_client_abi(self):
        transform = carla.Transform(carla.Location(x=1, y=2, z=3))
        self.assertAlmostEqual(transform.location.length(), np.sqrt(14), places=6)

    def test_lqr_stabilizes_linear_system(self):
        A = np.array([[1.0, 0.05], [0.0, 1.0]])
        B = np.array([[0.0], [0.05]])
        K = dlqr(A, B, np.eye(2), np.eye(1), n_it=200)
        self.assertLess(np.max(np.abs(np.linalg.eigvals(A + B @ K))), 1.0)
        x = np.array([1.0, 0.0])
        for _ in range(500):
            x = (A + B @ K) @ x
        self.assertLess(np.linalg.norm(x), 1e-4)

    def test_nominal_mpc_solves_straight_reference(self):
        controller = MPCTrackingController()
        controller.reset()
        controller.waypoints = []
        for x in range(30):
            pose = ControlPose()
            pose.x, pose.y, pose.o = float(x), 0.0, 0.0
            controller.waypoints.append(pose)
        controller.speed_profile = [5.0] * 30
        controller.actual_speed = 5.0
        controller.control_move()
        self.assertTrue(controller.solver.stats()["success"])
        self.assertTrue(np.isfinite([controller.cmd_vel.w, controller.cmd_vel.v]).all())
        self.assertLess(abs(controller.cmd_vel.w), 1e-5)
        self.assertEqual(controller.cmd_vel.v, 5.0)

    def test_adaptive_mpc_compiled_solver(self):
        controller = LatLonMpc()
        state = np.array([0.0, 0.0, 5.0, 0.0])
        for curvature in (0.0, 0.01):
            kappa = np.full(mcfg.N + 1, curvature)
            target = np.full(mcfg.N + 1, 5.0)
            controller.update_weights_by_curvature(kappa, 5.0, 5.0)
            status = controller.run(state, kappa, target)
            self.assertEqual(status, 0)
            self.assertTrue(np.isfinite(controller.x_sol).all())
            steer, throttle, brake = controller.get_carla_control()
            self.assertTrue(-1 <= steer <= 1 and 0 <= throttle <= 1 and 0 <= brake <= 1)

    def test_deepc_data_and_optimization(self):
        data = np.load(dcfg.DATA_FILE, allow_pickle=False)
        self.assertEqual(data.shape[1], 6)
        self.assertTrue(np.isfinite(data).all())
        H = load_and_process_data(dcfg.DATA_FILE)
        first = max(0, len(data) - dcfg.L + 1 - 2000)
        window = data[first:first + dcfg.L]
        np.testing.assert_allclose(H[:, 0], np.concatenate((window[:, :2].ravel(), window[:, 2:].ravel())))
        controller = DeePCController(H)
        past = data[first:first + dcfg.T_INI]
        steer, acc, solve_time = controller.run(past[:, :2].copy(), past[:, 2:].copy(), np.full(dcfg.N, 5.0), np.zeros(dcfg.N))
        self.assertGreater(solve_time, 0.0)  # The controller's infeasibility fallback returns zero.
        self.assertTrue(np.isfinite([steer, acc]).all())
        self.assertTrue(-dcfg.DELTA_MAX <= steer <= dcfg.DELTA_MAX)
        self.assertTrue(dcfg.A_MIN <= acc <= dcfg.A_MAX)
        for acceleration in (-100, 0, 100):
            s, t, b = acc_to_carla(acceleration, 100)
            self.assertTrue(-1 <= s <= 1 and 0 <= t <= 1 and 0 <= b <= 1)
            self.assertFalse(t > 0 and b > 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
