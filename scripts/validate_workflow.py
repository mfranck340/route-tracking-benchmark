#!/usr/bin/env python3
"""Validate the Docker runtime from controller checks to newly extracted metrics.

Start a dedicated CARLA 0.9.16 server first. Use --full-routes to require all
four controllers to reach the endpoint; the default run is limited to 300 steps.
"""
import argparse
import json
from pathlib import Path
import platform
import re
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import carla
import numpy as np
import pandas as pd
from code_control.controller.DeePC import config as cfg
from code_control.controller.DeePC.deepc_utils import load_and_process_data
from code_control.carla_scripts.utils.sim_setup import create_client

CONTROLLERS = ["LQR", "MPC_STANDARD", "MPC_ADAPTIVE", "DeePC"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--full-routes", action="store_true")
    args = parser.parse_args()
    out = args.output_dir.resolve()
    if out.exists():
        parser.error("Choose a new --output-dir; an existing report must not be overwritten")
    out.mkdir(parents=True)
    (out / "console").mkdir()
    report = {"status": "running", "python": platform.python_version(), "full_routes": args.full_routes, "route": 16, "speed_profile_m_s": [3.5, 10.0], "stages": []}
    report_path = out / "workflow-report.json"

    def save():
        report_path.write_text(json.dumps(report, indent=2) + "\n")

    def command(name, argv):
        stage = {"name": name, "status": "running", "log": f"console/{name}.log"}
        report["stages"].append(stage)
        save()
        print(f"Running {name}...", flush=True)
        start = time.monotonic()
        try:
            with (out / stage["log"]).open("w") as log:
                subprocess.run([sys.executable, *map(str, argv)], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=1800)
            stage["status"] = "passed"
        except Exception:
            stage["status"] = "failed"
            raise
        finally:
            stage["wall_time_s"] = round(time.monotonic() - start, 3)
            save()

    save()
    try:
        command("backend-smoke", [ROOT / "scripts/smoke_test.py"])
        client = create_client(args.host, args.port, timeout=30)
        report["carla_client_version"] = client.get_client_version()
        report["carla_server_version"] = client.get_server_version()
        client.get_world()
        for controller in CONTROLLERS:
            command(f"run-{controller}", ["-m", "code_control.carla_scripts.main", "--host", args.host, "--port", args.port, "--controller", controller, "--route", 16, "--vmin", 3.5, "--vmax", 10, "--max-steps", 8000 if args.full_routes else 300, "--output-dir", out / "runs"])
        check_args = [ROOT / "scripts/check_carla_runs.py", out / "runs"]
        if args.full_routes:
            check_args.append("--require-complete")
        command("check-runs", check_args)
        deepc_log = (out / "console/run-DeePC.log").read_text()
        if "Error DeePC:" in deepc_log or re.search(r"Info: 0\.0\s*$", deepc_log, re.MULTILINE):
            raise RuntimeError("The DeePC integration run reported an exception or optimization fallback")
        command("collect-offline-data", ["-m", "code_control.carla_scripts.main", "--host", args.host, "--port", args.port, "--controller", "MPC_ADAPTIVE", "--route", 16, "--vmin", 3.5, "--vmax", 10, "--max-steps", 300, "--collect-data", "--data-output", out / "offline/offline_data.npy"])
        data = np.load(out / "offline/offline_data.npy", allow_pickle=False)
        if data.ndim != 2 or data.shape[1] != cfg.m + cfg.p or len(data) < cfg.L or not np.isfinite(data).all():
            raise RuntimeError("Collected data is not a finite, usable six-column DeePC input")
        H = load_and_process_data(out / "offline/offline_data.npy")
        expected = (cfg.L * (cfg.m + cfg.p), min(2000, len(data) - cfg.L + 1))
        if H.shape != expected or not np.isfinite(H).all():
            raise RuntimeError("The collected data could not be converted to the expected Hankel matrix")
        report["offline_data_shape"] = list(data.shape)
        report["hankel_shape"] = list(H.shape)
        report["stages"].append({"name": "load-collected-data", "status": "passed"})
        command("extract-new-speed-metrics", ["-m", "code_control.carla_scripts.visualize.table_velocity", "--input-dir", out / "runs", "--output-dir", out / "metrics"])
        command("extract-new-scenario-metrics", ["-m", "code_control.carla_scripts.visualize.table_scenario", "--input-dir", out / "runs", "--output-dir", out / "metrics", "--vmin", 3.5, "--vmax", 10])
        metric_columns = ["cte_rmse", "heading_error_rmse", "v_error_rmse", "longitudinal_jerk_rms", "yaw_rate_rms", "compute_ms_p95"]
        for name in ("speed_profiles_summary.csv", "scenario_summary.csv"):
            summary = pd.read_csv(out / "metrics" / name)
            if len(summary) != 4 or set(summary.controller_raw) != set(CONTROLLERS) or not np.isfinite(summary[metric_columns]).all().all():
                raise RuntimeError(f"Incomplete extracted metrics: {name}")
            if not all(Path(name).name == name for name in summary.file):
                raise RuntimeError("A metric summary contains a local directory path")
        for name in ("table_speed_profiles_route16.tex", "table_scenarios_route_profile_3.5_10.tex"):
            if "--" in (out / "metrics" / name).read_text().replace("3.5--10.0", "3.5 to 10.0"):
                raise RuntimeError(f"Missing metric cells in {name}")
        command("extract-released-speed-metrics", ["-m", "code_control.carla_scripts.visualize.table_velocity", "--output-dir", out / "released-metrics"])
        command("extract-released-scenario-metrics", ["-m", "code_control.carla_scripts.visualize.table_scenario", "--output-dir", out / "released-metrics"])
        report["run_results"] = []
        for path in sorted((out / "runs").glob("log_route*.csv")):
            meta = json.loads(path.with_name(path.stem + "_meta.json").read_text())
            report["run_results"].append({"controller": meta["controller_type"], "rows": meta["rows"], "termination": meta["termination_reason"]})
        report["stages"].append({"name": "check-extracted-metrics", "status": "passed"})
        report["status"] = "passed"
        print(f"PASS: build-runtime workflow; report: {report_path}", flush=True)
    except Exception as exc:
        report["status"] = "failed"
        report["error"] = str(exc)
        print(f"FAIL: {exc}; inspect {report_path}", file=sys.stderr)
        raise
    finally:
        save()


if __name__ == "__main__":
    main()
