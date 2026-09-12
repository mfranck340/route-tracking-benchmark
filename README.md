<h1 align="center">From Model-Based to Data-Driven:<br>a Fair Benchmark of LQR, MPC, Adaptive MPC, and DeePC for Route Tracking Control</h1>

<p align="center">
  <img src="https://img.shields.io/badge/IEEE%20ITSC%202026-Accepted-success?style=for-the-badge&logo=ieee&logoColor=white" alt="Accepted at IEEE ITSC 2026">
  <img src="https://img.shields.io/badge/Simulator-CARLA%200.9.16-blue?style=for-the-badge" alt="CARLA 0.9.16">
  <img src="https://img.shields.io/badge/Code-Coming%20Soon-orange?style=for-the-badge" alt="Code coming soon">
</p>

<p align="center">
  🎉 <b>This paper has been accepted for presentation</b> 🎉<br>
  <b>at the 2026 IEEE International Conference on Intelligent Transportation Systems (ITSC 2026)</b>
</p>

---

<div align="center">
<pre>
🚧  ══════════════════════════════════════════════════════════  🚧
🚧                                                              🚧
🚧            ⚠️  REPOSITORY UNDER CONSTRUCTION  ⚠️             🚧
🚧                                                              🚧
🚧      The full implementation, controller configuration       🚧
🚧        files, and evaluation scripts will be released        🚧
🚧                        here shortly.                         🚧
🚧                                                              🚧
🚧  Stay tuned — ⭐ star / 👀 watch the repo to get notified.   🚧
🚧                                                              🚧
🚧  ══════════════════════════════════════════════════════════  🚧
</pre>
</div>

---

**Authors:** Franck Fierro, Rodrigo Gutiérrez-Moreno, Elena López-Guillén, Rafael Barea, Manuel Ocaña, and Luis M. Bergasa
Electronics Department, University of Alcalá (UAH), Spain.

## Overview

A **fair and reproducible benchmark for coupled lateral–longitudinal route tracking** in the [CARLA](https://carla.org/) simulator, comparing four controllers from model-based to data-driven under identical references, actuation limits, and tuning effort:

| Controller | Type | Summary |
|---|---|---|
| **LQR** | Model-based | Delay-compensated, speed-scheduled LQR on a linearized kinematic bicycle model. |
| **NMPC** | Model-based | Nominal nonlinear MPC on the kinematic bicycle model with input constraints. |
| **Adaptive NMPC** | Model-based (weight-adaptive) | Error-state NMPC in Frenet coordinates with curvature- and speed-aware weight scheduling. |
| **DeePC** | Data-driven | Data-enabled Predictive Control from Hankel matrices of measured input–output data, with no explicit plant model. |

**Protocol.** CARLA v0.9.16 at 20 Hz (Tesla Model 3), Leaderboard 1.0 training routes (Town03 route 16 as reference; routes 9, 31 and 49 for robustness), shared speed profile, identical ground-truth state and actuator limits, fixed controller configurations, and the same hardware for timing.

**Metrics.** Tracking accuracy (cross-track, heading and speed error), comfort-related smoothness (longitudinal jerk and yaw rate), and per-step computation time (p95).

**Experiments.** (1) Cross-scenario comparison on four routes with a common 0–10 m/s profile; (2) speed-profile sensitivity on a fixed route under four levels of aggressiveness.

**Key findings.** No single controller dominates:
- **LQR** — best lateral and heading tracking at ~1 ms compute.
- **DeePC** — best speed tracking, but ~90–100 ms per step limits 20 Hz deployment.
- **Adaptive NMPC** — balanced compromise: smoother than nominal NMPC at sub-millisecond cost.
- **NMPC** — solid constrained baseline, strongest for constant-speed regulation.

## Citation

The paper is accepted and will appear in the ITSC 2026 proceedings. Until the final version is published on IEEE Xplore, please use the following preliminary entry (it will be updated with pages and DOI once available):

```bibtex
@inproceedings{fierro2026benchmark,
  title     = {From Model-Based to Data-Driven: a Fair Benchmark of {LQR}, {MPC}, Adaptive {MPC}, and {DeePC} for Route Tracking Control},
  author    = {Fierro, Franck and Guti{\'e}rrez-Moreno, Rodrigo and L{\'o}pez-Guill{\'e}n, Elena and Barea, Rafael and Oca{\~n}a, Manuel and Bergasa, Luis M.},
  booktitle = {2026 IEEE International Conference on Intelligent Transportation Systems (ITSC)},
  year      = {2026},
  note      = {to appear}
}
```
