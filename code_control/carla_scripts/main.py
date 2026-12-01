"""Run one controller on one CARLA route from the repository root."""
import argparse
import math
import os
from pathlib import Path
import random


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller", choices=["LQR", "MPC_STANDARD", "MPC_ADAPTIVE", "DeePC"], default="LQR")
    parser.add_argument("--route", type=int, default=16)
    parser.add_argument("--vmin", type=float, default=0.0, help="Minimum reference speed in m/s")
    parser.add_argument("--vmax", type=float, default=10.0, help="Maximum reference speed in m/s")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--routes-file", type=Path, default=Path(os.environ.get("DDMPC_ROUTES_FILE", "leaderboard/data/routes_training.xml")))
    parser.add_argument("--output-dir", type=Path, default=Path("logs/experiments"))
    parser.add_argument("--seed", type=int, default=0, help="Seed for Python and NumPy; not a simulator determinism guarantee")
    parser.add_argument("--max-steps", type=int, help="Stop after this many control steps (for integration checks)")
    parser.add_argument("--collect-data", action="store_true", help="Collect DeePC training data with MPC_ADAPTIVE")
    parser.add_argument("--data-output", type=Path, default=Path("logs/offline_data.npy"))
    args = parser.parse_args(argv)
    if not (math.isfinite(args.vmin) and math.isfinite(args.vmax) and 0 <= args.vmin <= args.vmax and args.vmax > 0):
        parser.error("Require finite speeds with 0 <= vmin <= vmax and vmax > 0")
    if args.route < 0 or not 1 <= args.port <= 65535:
        parser.error("Require route >= 0 and a port in 1..65535")
    if args.max_steps is not None and args.max_steps < 1:
        parser.error("--max-steps must be positive")
    if args.collect_data and args.controller != "MPC_ADAPTIVE":
        parser.error("--collect-data requires --controller MPC_ADAPTIVE")
    if args.collect_data and args.data_output.suffix != ".npy":
        parser.error("--data-output must end in .npy")
    return args


def main(argv=None):
    args = parse_args(argv)
    if not args.routes_file.is_file():
        raise FileNotFoundError(f"Route XML not found: {args.routes_file}. See README.md for setup.")
    log_name = f"log_route{args.route}_{args.controller}_{args.vmin}_{args.vmax}.csv"
    log_path = args.output_dir / log_name
    if not args.collect_data:
        for path in (log_path, log_path.with_name(log_path.stem + "_meta.json")):
            if path.exists():
                raise FileExistsError(f"Output already exists: {path}. Choose a new --output-dir.")
    if args.collect_data and args.data_output.exists():
        raise FileExistsError(f"Data already exists: {args.data_output}. Choose a new --data-output.")

    import numpy as np
    from code_control.carla_scripts.simulation import Simulation
    random.seed(args.seed)
    np.random.seed(args.seed)
    if not args.collect_data:
        args.output_dir.mkdir(parents=True, exist_ok=True)
    if args.collect_data:
        args.data_output.parent.mkdir(parents=True, exist_ok=True)
    demo = Simulation()
    demo.host, demo.port = args.host, args.port
    # The inherited simulation_async flag means client-driven synchronous ticks.
    demo.simulation_async = True
    demo.xml_file, demo.route_id = str(args.routes_file), args.route
    demo.vmin, demo.vmax = args.vmin, args.vmax
    demo.controller_type = args.controller
    demo.mpc_collect_data = args.collect_data
    demo.path_file_collection = str(args.data_output)
    demo.enabled_logging = not args.collect_data
    demo.path_log = str(args.output_dir)
    demo.max_steps = args.max_steps
    original_settings = None
    try:
        demo.setup()
        original_settings = demo.world.get_settings()
        demo.run()
    finally:
        # Release the actor and restore settings after completion or interruption.
        try:
            if demo.logger is not None:
                demo.logger.metadata.update({"termination_reason": demo.termination_reason or "interrupted_or_error", "control_steps": demo.control_steps})
                demo.logger.save()
        finally:
            try:
                if demo.vehicle is not None and demo.vehicle.is_alive:
                    demo.vehicle.destroy()
            finally:
                if demo.world is not None and original_settings is not None:
                    demo.world.apply_settings(original_settings)


if __name__ == "__main__":
    main()
