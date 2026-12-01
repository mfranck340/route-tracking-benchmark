# Release validation

Validated on **1 December 2026**, using Linux x86_64, a Docker Ubuntu 22.04/Python 3.10 environment, and CARLA 0.9.16. These are release engineering checks, not a rerun of the paper's complete experimental protocol.

## Checks completed

| Check | Result |
| --- | --- |
| Docker build with `--pull --no-cache` | Passed; dependencies installed, acados compiled, Adaptive NMPC solver generated |
| Backend and numerical smoke tests | 5/5 passed, also run as part of the image build |
| Image with the repository mounted and the user's UID/GID | Passed; compiled solver remains accessible under `/opt` |
| Native `setup.sh` in a fresh Python 3.10 virtual environment | Passed; scientific dependencies imported |
| Short CARLA integration | All four controllers ran for 300 control steps each |
| Full CARLA route integration | All four controllers reached route 16's endpoint |
| New offline-data collection | 300 collection steps produced a finite 279 × 6 NumPy array; DeePC loaded it and built a 360 × 220 Hankel matrix |
| Scenario and speed-profile evaluation | CSV summaries and LaTeX tables extracted from both freshly generated runs and the supplied data |
| MATLAB R2025b | Four metric rows and all 28 plot PNGs generated successfully |
| README media | Log-based overview/replay generated and inspected; additional RGB vehicle-camera recording captured and inspected |

## Complete workflow replay for the reviewed release

The current image was rebuilt with `--pull --no-cache`, including all five numerical/backend tests and `pip check`. The complete workflow then ran as the host UID/GID, with a writable result volume and a dedicated CARLA server:

```bash
make build-clean IMAGE_NAME=control-ddmpc:review
make validate-full IMAGE_NAME=control-ddmpc:review CARLA_PORT=2100 RUN_NAME=review-complete
```

All **13 workflow stages passed**. The four complete route runs produced 20,431 control steps, followed by new offline-data collection (279 × 6), DeePC Hankel loading (360 × 220), and metric extraction from the new runs and the archived inputs. Each new summary contains one finite metric row per controller; source files are identified by basename rather than local directory paths.

The machine-readable [workflow receipt](validation/workflow-report.json) records the image ID, build-log hash, stages, data shapes, and route-completion results. Console paths in that receipt refer to local output generated when reproducing the check. Console logs and raw validation-run data are kept outside the public release. Wall times in the receipt describe this validation run, not the paper's timing benchmark.

The new metric-input/output options reproduce the existing LaTeX tables from the supplied data byte for byte. Controller equations, weights, original datasets, and metric definitions are unchanged.

## Full-route checks

Town03, route 16, Tesla Model 3, 3.5–10 m/s, nominal simulation interval 0.05 s. The CARLA server used `-nullrhi -nosound`; this exercises physics and control without GPU rendering.

| Controller | Logged steps | Simulation time [s] | Termination |
| --- | ---: | ---: | --- |
| `LQR` | 4,009 | 200.40 | `route_complete` |
| `MPC_STANDARD` | 3,989 | 199.40 | `route_complete` |
| `MPC_ADAPTIVE` | 6,474 | 323.65 | `route_complete` |
| `DeePC` | 5,959 | 297.90 | `route_complete` |

The 20,431 logged steps passed checks for finite states, increasing time, 0.05 s intervals, metadata consistency, normalized actuator bounds, and successful endpoint termination. The full DeePC run reported no controller exceptions or optimization-failure fallback lines. Simulation time is not wall-clock runtime. These timings and trajectories are not claimed to reproduce the final paper's results exactly.

## Reproduce the checks

Start a dedicated CARLA 0.9.16 server without rendering:

```bash
CARLA_DIR=/absolute/path/to/CARLA
"$CARLA_DIR/CarlaUE4.sh" -nullrhi -nosound
```

From the released repository root in another terminal:

```bash
make build-clean
make validate-full RUN_NAME=full-check
```

The default address is `localhost:2000`. Use `CARLA_HOST=... CARLA_PORT=...` when needed. For a faster bounded check, run `make validate RUN_NAME=quick-check`; it stops each controller after 300 steps and does not claim endpoint completion. Both modes collect new offline data and extract CSV/LaTeX metrics. Use a fresh `RUN_NAME` for each check.

See the [README](../README.md) for individual build, simulation, collection, and extraction commands.

## Corrections verified

- The container installs CARLA and acados at build time and starts without fetching packages from the host.
- CARLA clients use a writable per-UID cache, fixing a failure for numeric Docker users without a home-directory entry.
- Spline exports use the selected run/collection output folder, avoiding writes into the image's source directory.
- Extraction scripts accept input/output folders and export CSV summaries alongside the original LaTeX tables.
- The generator uses the acados v0.6.1 API and its compiled module is available when source files are mounted.
- LQR/NMPC steering requests are clipped to CARLA's normalized [-1, 1] input range before application and logging. The full LQR route was repeated after the out-of-range request was detected.
- Offline data collection writes the six-column layout accepted by the supplied DeePC loader, rather than an experimental ten-column layout.
- MATLAB distribution plots use base MATLAB `boxchart` and jerk analysis reads the provided `longitudinal_jerk` column.

Controller tuning weights, horizons, model equations, and the historical data files were not changed.

## Rendering limitation and verified camera capture

On the local NVIDIA GeForce RTX 5070 Ti / driver 580.178.04 setup, the CARLA 0.9.16 server crashed with a segmentation fault when loading Town03 in `-RenderOffScreen` mode. This also happened in a direct map-load probe without the project runner. The same map and all four controllers passed with `-nullrhi`.

A subsequent recording test succeeded when Town03 was selected as the initial map in CARLA's local configuration, avoiding the runtime map switch. The LQR controller then ran for 500 steps with GPU rendering, producing 501 contiguous 960 × 540 RGB camera frames. An eight-second excerpt is the main README vehicle GIF. The original CARLA configuration was restored afterward.

The full-route checks above still use `-nullrhi`. RGB capture with the startup-map workaround is now verified; the runtime map-switch crash remains a limitation. The older trajectory-replay GIF remains available separately. See [recording instructions](RECORDING.md) and CARLA's [rendering options](https://carla.readthedocs.io/en/latest/adv_rendering_options/) and [GPU-free primary server option](https://carla.readthedocs.io/en/latest/adv_multigpu/).

## Versions and scope

Docker pins Python dependencies with `constraints-docker.txt` and source dependencies with commit IDs in the Dockerfile. acados source is v0.6.1; its upstream Python packaging metadata still labels `acados_template` as 0.5.1. The source commit identifies the tested revision.

The environment record is `validation-environment.txt`. The original paper's package revisions, final manuscript, and original timing hardware were not supplied. Functional checks and a fixed simulated sampling interval do not establish hard real-time performance.
