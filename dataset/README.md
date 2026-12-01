# Released simulation data

All included trajectories are CARLA simulation records. No real-vehicle ROS recordings are included.

| Directory | Selection | Purpose |
| --- | --- | --- |
| `deepc-data/` | `offline_data_mpc_route16_20hz_dinamicVel.npy` | Offline data directly referenced by the DeePC configuration |
| `exp_scenarios/` | 16 CSV files and their 16 JSON metadata files | Routes 9, 16, 31, 49; four controllers; 0–10 m/s |
| `exp_velocity/` | 20 CSV files and their 20 JSON metadata files | Route 16; four controllers; profiles 0–10, 3.5–10, 5–5, 5–10, 10–10 m/s |

The NumPy array is numeric with six columns in this order: acceleration command [m/s²], steering angle [rad], velocity [m/s], yaw rate [rad/s], lateral error [m], heading error [rad]. The collection code aligns the previous applied input with the resulting measured state. Load with `numpy.load(path, allow_pickle=False)`. The filename is retained for compatibility with the source configuration.

Each CSV has a matching `_meta.json` describing the vehicle, map, route, controller, nominal interval, row count, column list, and derivative conventions. Logged positions refer to the simulated CARLA map. Metadata and numeric logs have been preserved byte for byte from the development inputs; `MANIFEST.sha256` records their hashes.

Scenario and speed-profile logs for route 16 represent separate recorded files and are intentionally retained in their respective experiment groups. The speed-profile script evaluates all five available profiles; the development README described four, and the final accepted manuscript was not supplied to resolve that difference. No claims of exact correspondence to the published tables or figures are made here.

The remaining training/validation collections, exploratory runs, earlier plots, and generated LaTeX tables are omitted. Run the provided scripts to regenerate the tables under `logs/tables/`.

The historical LQR `steer` column includes a few requested commands above the normalized upper bound of 1. The current runner explicitly clips LQR/NMPC steering requests to CARLA's [-1, 1] input range before application and logging. Historical logs are preserved rather than rewritten.
