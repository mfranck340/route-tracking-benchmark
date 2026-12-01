# Reproducibility and release scope

The controller weights, horizons, model equations, limits, and input/output conventions are retained from the development source. The release preparation changes only packaging and selected execution support:

- A command line entrypoint replaces the default multi-route data-collection loop. It selects a single route, enables experiment logging, checks arguments, protects existing outputs, and releases the vehicle/restores world settings on exit.
- DeePC locates its supplied offline dataset relative to the project, without a container-specific absolute path.
- Map changes return the new CARLA world handle to the simulation.
- Spline exports use the selected run/collection output directory, so a client container can run with the host UID without writing into its read-only source tree.
- CARLA clients use an explicit per-UID temporary cache (override with `DDMPC_CARLA_CACHE_DIR`), including numeric Docker users without a home-directory entry.
- DeePC error handling initializes diagnostic variables before solving.
- LQR/NMPC steering requests are explicitly clipped to CARLA's normalized [-1, 1] input range before application and logging. The full-route check found eight out-of-range LQR requests in the original path; the historical dataset also contains this behavior and is preserved unchanged.
- The acados generator uses the pinned v0.6.1 API, builds from its configured export directory, and loads the compiled solver from the configured location. Docker keeps generated code under `/opt` so mounting the source does not hide it.
- An unused earlier collection loop and a commented obsolete speed planner are excluded. The active collection algorithm is retained, but its output is restricted to the six columns accepted by the supplied DeePC loader; the unused four clean-target columns from an experimental ten-column format are omitted.
- Table scripts accept `--input-dir` and `--output-dir`, preserve the default released-data inputs, and export CSV summaries alongside LaTeX. Source basenames are recorded without local directory paths. The metric formulas and Adaptive NMPC labels are unchanged.
- `validate_workflow.py` runs numerical checks, the four controllers, run validation, data collection/Hankel loading, and extraction from both new and released data. `make validate-full` requires route completion.
- The MATLAB entrypoint uses the included route-16 velocity logs for all four controllers. Distribution plots use base MATLAB `boxchart`; jerk analysis reads the provided `longitudinal_jerk` column, with the original acceleration-based calculation as a fallback.
- An optional `--max-steps` limit supports bounded integration tests. Metadata records whether a route completed, reached the step limit, or was interrupted.
- The benchmark figure and trajectory-replay GIF are derived from the released logs. A separate RGB camera GIF records LQR driving in CARLA; its capture script and provenance are included.

The source data files are unchanged. Table metrics, including the original mean-rank tie behavior, are retained. The Python tables discard samples with `t_sim < 2.0`. The MATLAB helper trims time relative to the first sample; this can select a slightly different boundary sample.

## Limits

The original Python dependency versions, acados revision, Leaderboard checkout commit, hardware configuration, final accepted manuscript, and final figure-generation selection were not available. Native requirements specify compatibility ranges. Docker uses exact Python package constraints and source commits for acados, its dependencies, CARLA helpers, and route definitions. This is a newly validated environment, not a reconstruction of the unrecorded original environment. See `validation-environment.txt` and [VALIDATION.md](VALIDATION.md).

The nominal simulation interval is 0.05 s. Synchronous simulation can advance with that interval even if the controller takes more than 50 ms of wall time; this does not demonstrate real-time feasibility. The inherited internal `simulation_async=True` flag actually enables synchronous client-driven ticks.

Python and NumPy are seeded by the runner. CARLA/GPU execution and solver behavior may vary across machines and dependency versions. The existing per-controller reference processing and actuator mappings are preserved; their mathematical equivalence has not been independently established by this packaging review.

Validation includes a Docker build without cached build steps, acados compilation and solver generation, five numerical/backend tests, the native setup script, CARLA integration, table generation, MATLAB plotting, and README media generation. The exact integration scope and the observed GPU rendering limitation are recorded in [VALIDATION.md](VALIDATION.md).
