#!/usr/bin/env python3
"""Validate saved CARLA runs, optionally requiring all four complete routes."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd

CONTROLLERS = {"LQR", "MPC_STANDARD", "MPC_ADAPTIVE", "DeePC"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--require-complete", action="store_true")
    args = parser.parse_args()
    reports = []
    for path in sorted(args.directory.rglob("log_route*.csv")):
        df = pd.read_csv(path)
        meta = json.loads(path.with_name(path.stem + "_meta.json").read_text())
        assert len(df) > 0 and len(df) == meta["rows"], f"Row count mismatch: {path.name}"
        assert list(df.columns) == meta["columns"], f"Column mismatch: {path.name}"
        assert np.isfinite(df[["t_sim", "x", "y", "v_3d", "cte", "heading_error", "compute_ms"]]).all().all(), f"Non-finite states: {path.name}"
        assert (df.t_sim.diff().dropna() > 0).all(), f"Invalid time ordering: {path.name}"
        np.testing.assert_allclose(df.t_sim.diff().dropna(), meta["dt_nominal"], atol=1e-5)
        for column, lower, upper in (("steer", -1, 1), ("throttle", 0, 1), ("brake", 0, 1)):
            assert df[column].between(lower - 1e-6, upper + 1e-6).all(), f"Invalid actuation: {path.name} {column}"
        assert set(df.status.dropna()) <= {"OK"}, f"Reported controller error: {path.name}"
        reason = meta.get("termination_reason", "unknown")
        if args.require_complete:
            assert reason == "route_complete", f"Run did not reach route endpoint: {path.name}: {reason}"
        reports.append({
            "controller": meta["controller_type"], "rows": len(df),
            "duration_sim_s": round(float(df.t_sim.iloc[-1]), 2),
            "termination": reason,
            "cte_rmse_m": round(float(np.sqrt(np.mean(df.cte ** 2))), 4),
            "compute_p95_ms": round(float(df.compute_ms.quantile(0.95)), 3),
        })
    assert {row["controller"] for row in reports} == CONTROLLERS, "Expected a validated run from each controller"
    print(json.dumps(reports, indent=2))
    print("PASS: all four controllers; finite states, actuation bounds, fixed simulation step, metadata, and termination")


if __name__ == "__main__":
    try:
        main()
    except (AssertionError, KeyError, ValueError, OSError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        raise SystemExit(1)
