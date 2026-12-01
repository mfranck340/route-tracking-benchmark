<h1 align="center">From Model-Based to Data-Driven:<br>a Fair Benchmark of LQR, MPC, Adaptive MPC, and DeePC for Route Tracking Control</h1>


<p align="center">
  <img src="https://img.shields.io/badge/IEEE%20ITSC%202026-Accepted-success?style=for-the-badge" alt="Accepted at IEEE ITSC 2026">
  <img src="https://img.shields.io/badge/Simulator-CARLA%200.9.16-blue?style=for-the-badge" alt="CARLA 0.9.16">
  <img src="https://img.shields.io/badge/Controllers-LQR%20NMPC%20Adaptive%20NMPC%20DeePC-orange?style=for-the-badge" alt="Four controllers: LQR, NMPC, Adaptive NMPC and DeePC">
</p>

<p align="center">
  🎉 <b>This paper has been accepted for presentation</b> 🎉<br>
  <b>at the 2026 IEEE International Conference on Intelligent Transportation Systems (ITSC 2026)</b>
</p>

![Tesla Model 3 driving through CARLA Town03 under the project LQR controller](assets/carla-driving.gif)

*In-simulator RGB camera recording: Tesla Model 3, LQR controller, Town03 / route 16. Eight seconds at normal simulation speed, viewed from a chase camera. [Recording instructions](docs/RECORDING.md).*

Research code accompanying the paper accepted at the **2026 IEEE International Conference on Intelligent Transportation Systems (ITSC 2026)**.

**Authors:** Franck Fierro, Rodrigo Gutiérrez-Moreno, Elena López-Guillén, Rafael Barea, Manuel Ocaña, and Luis M. Bergasa.  
Electronics Department, University of Alcalá (UAH), Spain.

This repository provides four route-tracking controllers for CARLA 0.9.16, the offline input–output data used by DeePC, selected simulation logs, and evaluation scripts. The paper DOI and proceedings details are pending.

| CLI controller | Paper name | Implementation |
| --- | --- | --- |
| `LQR` | LQR | Speed-scheduled lateral LQR and longitudinal PI control |
| `MPC_STANDARD` | NMPC | Nonlinear MPC with CasADi |
| `MPC_ADAPTIVE` | Adaptive NMPC | Frenet error-state MPC with scheduled weights and acados |
| `DeePC` | DeePC | Data-enabled predictive control with OSQP |

## Benchmark overview

![Animated comparison of the released LQR, NMPC, Adaptive NMPC and DeePC trajectories](assets/route-tracking.gif)

*Replay of the released logs on Town03, route 16, with a 3.5–10 m/s profile. The four recorded runs are synchronized by simulation time and played faster for viewing. This trajectory plot is separate from the RGB camera recording above.*

[Static results figure](assets/benchmark-overview.png). Regenerate the log-based visuals with `make media` after installing `requirements.txt` and `requirements-media.txt`. To record another vehicle-camera clip, see [docs/RECORDING.md](docs/RECORDING.md).

## Contents

- `code_control/controller/`: controller implementations, parameters, and acados code generator.
- `code_control/carla_scripts/`: single-route command line runner, CARLA utilities, logging, and table generation.
- `dataset/deepc-data/`: the single offline NumPy array referenced by DeePC.
- `dataset/exp_scenarios/`: four controllers on routes 9, 16, 31, and 49 at 0–10 m/s.
- `dataset/exp_velocity/`: four controllers on route 16 with five speed profiles.
- `matlab/`: optional metric and plotting utilities for the supplied logs.
- `assets/`: an RGB vehicle-camera GIF, a benchmark figure, and an animated replay of the released logs.
- `scripts/validate_workflow.py`: automated simulation, collection, and metric-extraction checks.
- `scripts/check_release.py` and `MANIFEST.sha256`: publication checks and file integrity.

The simulator, third-party source trees, generated solvers, and runtime outputs are installed or generated locally.

## Quick start with Docker

Use **Linux x86_64**, Docker Engine, and GNU Make. Run commands from the released repository root: the directory containing this README, `Dockerfile`, and `Makefile`.

The image installs Python 3.10, the CARLA 0.9.16 client, navigation helpers, pinned route definitions, all four controller backends, and the compiled Adaptive NMPC solver. It contains the project code and released data. **You do not need to run `setup.sh`, clone Leaderboard, or install acados/Python packages on the host for Docker.** The CARLA simulator server is downloaded and started separately.

### 1. Build the image from scratch

```bash
make build-clean
make smoke
```

`build-clean` runs `docker build --pull --no-cache` and includes five backend/numerical tests. `make smoke` reruns those five tests in the resulting image; it does not connect to a CARLA server.

### 2. Extract metrics from the included data (no server needed)

On the host:

```bash
make run
```

Inside the container:

```bash
make tables
exit
```

The CSV summaries and LaTeX tables persist under `logs/tables/` on the host. `make run` mounts the repository and uses the host user's UID/GID. The compiled solver remains under `/opt`, so mounting the source does not hide it.

### 3. Start the CARLA server and run a controller

Download CARLA **0.9.16** from the [official release](https://github.com/carla-simulator/carla/releases/tag/0.9.16), including the maps required by the routes. Set the path below to your extracted CARLA installation and run this in a separate **host terminal**:

```bash
CARLA_DIR=/absolute/path/to/CARLA
"$CARLA_DIR/CarlaUE4.sh" -nullrhi -nosound
```

This mode runs physics without GPU rendering and supports the benchmark's ground-truth state inputs. For RGB cameras use a rendered server and the [recording instructions](docs/RECORDING.md), including the initial-map workaround observed on the validation machine.

Back in the repository's host terminal:

```bash
mkdir -p logs
docker run --rm --user "$(id -u):$(id -g)" --network host \
  -v "$PWD/logs:/results" control-ddmpc \
  python3 -m code_control.carla_scripts.main \
  --controller LQR --route 16 --vmin 3.5 --vmax 10 \
  --output-dir /results/runs
```

Other controller choices are `MPC_STANDARD`, `MPC_ADAPTIVE`, and `DeePC`. Each writes its own CSV and JSON metadata under `logs/runs/`. Run the other choices with the same output directory to compare all four. To repeat an existing controller/route/profile, choose a new output directory; existing logs are protected from overwrite. For a short run, append `--max-steps 300`.

The default server address is `localhost:2000`; override `--host` and `--port` when needed. Use a dedicated simulation session because the runner reloads the world.

### 4. Collect new DeePC offline data

With the server still running:

```bash
docker run --rm --user "$(id -u):$(id -g)" --network host \
  -v "$PWD/logs:/results" control-ddmpc \
  python3 -m code_control.carla_scripts.main \
  --controller MPC_ADAPTIVE --route 16 --vmin 3.5 --vmax 10 \
  --collect-data --max-steps 300 --data-output /results/offline/offline_data.npy
```

This bounded collection checks the six-column interface and produces a numeric NumPy file under `logs/offline/`. Remove `--max-steps` to collect the complete route. A short collection is not a guarantee of sufficient excitation for DeePC training. The default DeePC controller continues to use the supplied dataset until `DATA_FILE` in its configuration is changed.

### 5. Extract metrics from your new simulation logs

```bash
docker run --rm --user "$(id -u):$(id -g)" \
  -v "$PWD/logs:/results" control-ddmpc \
  python3 -m code_control.carla_scripts.visualize.table_velocity \
  --input-dir /results/runs --output-dir /results/metrics
```

This writes `logs/metrics/speed_profiles_summary.csv` and `table_speed_profiles_route16.tex`. Input files must use the runner's `log_route...csv` format. The scenario script also accepts `--input-dir`, `--output-dir`, `--vmin`, and `--vmax`; both scripts keep the existing 2 s warm-up and metric definitions. Summary CSVs store source basenames rather than personal directory paths.

### Complete workflow check

With CARLA running, choose one of these checks from the host:

```bash
# 300 control steps per controller, collection, data loading, and metric extraction:
make validate RUN_NAME=quick-check

# Require all four controllers to reach the endpoint of route 16:
make validate-full RUN_NAME=full-check
```

Each check requires a fresh `RUN_NAME`. Both run the numerical tests, execute the four controllers, validate their logs, collect new offline data, load it into DeePC's Hankel builder, and extract CSV/LaTeX metrics from the **new** runs and the supplied data. Results, console logs, and `workflow-report.json` are saved under `logs/<RUN_NAME>/`.

Use `CARLA_HOST=... CARLA_PORT=...` to change the server and `IMAGE_NAME=...` to choose another image. `make validate-full` checks route 16 at 3.5–10 m/s; it is not the complete grid of scenarios and speed profiles from the paper. See [docs/VALIDATION.md](docs/VALIDATION.md) for the execution record and known limits.

Python packages are pinned by `constraints-docker.txt`; source commits are pinned in the Dockerfile. The resolved package list is also stored inside the image as `/opt/validation-requirements.txt`.

## Evaluate the supplied logs without Docker

This path requires no simulator, GPU, or acados installation:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
make tables
```

The CSV metric summaries and two LaTeX tables are written to `logs/tables/`. Metrics use the recorded CSV columns after a 2 s warm-up: tracking errors, longitudinal jerk, yaw rate, and computation time. See [dataset/README.md](dataset/README.md) for the exact selection and [docs/REPRODUCIBILITY.md](docs/REPRODUCIBILITY.md) for limits on reproducing the paper.

## Native installation (optional)

Use Linux x86_64 and Python 3.10 for the CARLA wheel used by the Docker workflow. Run all commands from the repository root.

1. Download CARLA **0.9.16** from the [official releases](https://github.com/carla-simulator/carla/releases/tag/0.9.16), including the maps required by your routes. Extract it as `CARLA/`, or mount your existing installation there. Do not commit the simulator.
2. Obtain the Leaderboard 1.0 route definitions:

   ```bash
   git clone --branch leaderboard-1.0 --single-branch https://github.com/carla-simulator/leaderboard.git leaderboard
   ```

   Only `leaderboard/data/routes_training.xml` is used. Neither the Leaderboard evaluator nor Scenario Runner is needed by this runner. Record the downloaded commit for your experiment; the original checkout commit was not retained.
3. Prepare the environment and expose CARLA's navigation helpers:

   ```bash
   ./setup.sh
   source .venv/bin/activate
   export PYTHONPATH="$PWD/CARLA/PythonAPI/carla${PYTHONPATH:+:$PYTHONPATH}"
   ```

   `setup.sh` installs scientific dependencies and the local Python 3.10 CARLA wheel. It does not download the simulator or compile acados.
4. Start the server in a separate terminal, for example:

   ```bash
   ./CARLA/CarlaUE4.sh -nullrhi -nosound
   ```

5. Run one route:

   ```bash
   python -m code_control.carla_scripts.main --controller LQR --route 16 --vmin 0 --vmax 10
   python -m code_control.carla_scripts.main --controller MPC_STANDARD --route 16 --vmin 0 --vmax 10
   python -m code_control.carla_scripts.main --controller DeePC --route 16 --vmin 0 --vmax 10
   ```

   The runner uses synchronous simulation ticks with a nominal controller interval of 0.05 s. It writes CSV/JSON logs to `logs/experiments/`. To repeat an existing run, choose a new `--output-dir`; existing experiment files are protected from overwrite. The server world is reloaded when connecting. Use a dedicated simulation session.

### Adaptive NMPC

Build and install acados using its [official installation instructions](https://docs.acados.org/installation/index.html) and [Python interface instructions](https://docs.acados.org/python_interface/index.html). A C compiler, CMake, Cython, CasADi, and the acados template renderer are required. The source generator uses the acados v0.6.1 interface (`N_horizon` and `code_gen_options`). Docker pins and builds that revision; use the same revision for a native installation.

For a local installation under `code_control/third_party/acados`:

```bash
export ACADOS_SOURCE_DIR="$PWD/code_control/third_party/acados"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
python -m pip install cython
python -m pip install -e "$ACADOS_SOURCE_DIR/interfaces/acados_template"
python -m code_control.controller.MPC_ADAPTIVE.generate_code
python -m code_control.carla_scripts.main --controller MPC_ADAPTIVE --route 16 --vmin 0 --vmax 10
```

Generated code stays outside version control. To collect new offline data with Adaptive NMPC:

```bash
python -m code_control.carla_scripts.main --controller MPC_ADAPTIVE --route 16 --collect-data --data-output logs/offline_data.npy
```

The collection output has the six-column format accepted by the DeePC loader. A bounded collection is an interface test, not a guarantee of sufficient excitation for a trained controller.

The default DeePC controller continues to use the supplied dataset; changing it requires editing `DATA_FILE` in its configuration.

## Optional MATLAB analysis

In MATLAB, change into `matlab/` and run `main_plot`. It reads the four supplied route-16 logs at 3.5–10 m/s and writes figures and metrics to `matlab/out/`. The plotting pipeline uses `boxchart` and was checked with base MATLAB R2025b; Statistics and Machine Learning Toolbox is not required. This is a general analysis pipeline, not an assertion that it reproduces the final paper figures exactly.

## Citation

```bibtex
@inproceedings{fierro2026benchmark,
  title = {From Model-Based to Data-Driven: a Fair Benchmark of {LQR}, {MPC}, Adaptive {MPC}, and {DeePC} for Route Tracking Control},
  author = {Fierro, Franck and Guti{\'e}rrez-Moreno, Rodrigo and L{\'o}pez-Guill{\'e}n, Elena and Barea, Rafael and Oca{\~n}a, Manuel and Bergasa, Luis M.},
  booktitle = {2026 IEEE International Conference on Intelligent Transportation Systems (ITSC)},
  year = {2026},
  note = {Accepted; proceedings details pending}
}
```

## License

A license for this code and the included simulation data has not yet been selected by the authors. No open-source license is granted by this release. External dependencies retain their respective licenses; obtain them from their official sources.

## Publication checks

```bash
python3 scripts/check_release.py
```

Run this on a clean publication export, before creating `.git`, installing a local environment, or generating runtime outputs. It verifies the exact file manifest, hashes, Python syntax, unsafe file types, and selected credential/path patterns. It is a bounded check, not a guarantee that every possible secret can be detected. Publish this directory as a **new repository with a fresh history**, rather than making the development repository public. Keep this release's `.gitignore` and `.dockerignore` in the published root.
