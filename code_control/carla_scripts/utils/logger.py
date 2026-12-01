import os
import csv
import json
import time
import math
from dataclasses import dataclass, asdict
from typing import Optional, Dict, Any, List


@dataclass
class LogRow:
    # time
    t_sim: float          # seconds (CARLA world time)
    tick: int             # tick index since start

    # state (world)
    x: float
    y: float
    yaw: float            # rad
    vx: float
    vy: float
    vz: float
    v_xy: float           # m/s (planar speed)
    v_3d: float           # m/s (includes vz)
    yaw_rate: float       # rad/s

    # reference
    x_ref: float
    y_ref: float
    yaw_ref: float        # rad
    v_ref: float

    # errors
    cte: float
    heading_error: float
    kappa_ref: float
    v_error: float

    # control applied (CARLA normalized)
    steer: float
    throttle: float
    brake: float

    # optional “raw” commands (if you have them)
    steer_rad: Optional[float] = None
    acc_cmd: Optional[float] = None

    # diagnostics
    compute_ms: Optional[float] = None
    status: str = "OK"
    sat_steer: int = 0
    sat_throttle: int = 0
    sat_brake: int = 0

    # Comfort
    longitudinal_acceleration: Optional[float] = None  # m/s^2
    longitudinal_jerk: Optional[float] = None          # m/s^3
    yaw_acceleration: Optional[float] = None           # rad/s^2


class ExperimentLogger:
    """
    Logger aligned with CARLA synchronous runs.

    Key changes vs your previous version:
    - Uses world snapshot time when available.
    - Derivatives use *measured* dt_eff by default.
    - Only falls back to nominal dt when dt_eff is too small (duplicate snapshot / no tick).
      (No more "dt clamp to nominal when dt_eff is large", which can artificially amplify spikes.)
    - Computes longitudinal accel from v_lon = projection of world velocity onto heading.
    """

    def __init__(
        self,
        vehicle,
        dt: float,
        out_csv_path: str,
        metadata: Optional[Dict[str, Any]] = None,
        sat_eps: float = 1e-3,
        world=None,
        prefer_world_time: bool = True,
        min_dt_ratio: float = 0.5,   # if dt_eff < min_dt_ratio*dt -> use nominal dt
        max_dt_ratio: float = 5.0,   # optional cap: if dt_eff > max_dt_ratio*dt -> cap (keeps outliers from dominating)
        cap_large_dt: bool = False,  # set True if you prefer to cap large dt_eff; default False (use real dt)
    ):
        self.vehicle = vehicle
        self.dt = float(dt)
        self.out_csv_path = out_csv_path
        self.metadata = metadata or {}
        self.sat_eps = float(sat_eps)

        self.world = world
        self.prefer_world_time = prefer_world_time

        self.min_dt_ratio = float(min_dt_ratio)
        self.max_dt_ratio = float(max_dt_ratio)
        self.cap_large_dt = bool(cap_large_dt)

        self._rows: List[LogRow] = []
        self._tick: int = 0
        self._t0_sim: Optional[float] = None
        self._t0_wall: Optional[float] = None

        out_dir = os.path.dirname(out_csv_path)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)

    # ---------- helpers ----------
    def _sat_flag(self, value: float) -> int:
        return int(abs(value) >= (1.0 - self.sat_eps))

    def _get_sim_time(self) -> float:
        """Simulation time in seconds (prefer world snapshot elapsed_seconds)."""
        if self.prefer_world_time and self.world is not None:
            snap = self.world.get_snapshot()
            t = float(snap.timestamp.elapsed_seconds)
            if self._t0_sim is None:
                self._t0_sim = t
                return 0.0
            return t - self._t0_sim

        # fallback: wall clock
        if self._t0_wall is None:
            self._t0_wall = time.perf_counter()
            return 0.0
        return time.perf_counter() - self._t0_wall

    @staticmethod
    def _v_lon(vx: float, vy: float, yaw_rad: float) -> float:
        """Longitudinal speed: projection of world velocity onto heading."""
        return math.cos(yaw_rad) * vx + math.sin(yaw_rad) * vy

    def _robust_dt(self, dt_eff: float) -> float:
        """
        Robust dt for derivatives.

        - If dt_eff is too small (e.g., duplicate snapshot / missing tick), use nominal dt.
        - If dt_eff is large (missed ticks / jitter), use the REAL dt_eff by default.
          (Optionally cap it if cap_large_dt=True.)
        """
        if not math.isfinite(dt_eff) or dt_eff <= 0.0:
            return self.dt

        # too small -> likely duplicate snapshot (no tick)
        if dt_eff < self.min_dt_ratio * self.dt:
            return self.dt

        # large -> keep real dt, or cap if desired
        if self.cap_large_dt and dt_eff > self.max_dt_ratio * self.dt:
            return self.max_dt_ratio * self.dt

        return dt_eff

    # ---------- public API ----------
    def log_step(
        self,
        *,
        ref: Dict[str, float],
        errs: Dict[str, float],
        v_ref: float,
        steer: float,
        throttle: float,
        brake: float,
        steer_rad: Optional[float] = None,
        acc_cmd: Optional[float] = None,
        compute_ms: Optional[float] = None,
        status: str = "OK",
        # choose what speed to use for v_error:
        v_error_mode: str = "3d",  # "xy" or "3d"
    ) -> None:
        """
        Logs one timestep.

        Expected dicts:
          ref:  {"x_ref":..., "y_ref":..., "yaw_ref":...}
          errs: {"cte":..., "heading_error":..., "kappa_ref":...}
        """

        # time (needed for derivatives)
        t_sim = self._get_sim_time()

        tf = self.vehicle.get_transform()
        vel = self.vehicle.get_velocity()
        ang = self.vehicle.get_angular_velocity()

        x = tf.location.x
        y = tf.location.y
        yaw = math.radians(tf.rotation.yaw)

        vx, vy, vz = float(vel.x), float(vel.y), float(vel.z)
        v_xy = math.sqrt(vx * vx + vy * vy)
        v_3d = math.sqrt(vx * vx + vy * vy + vz * vz)

        # CARLA angular velocity z is typically deg/s -> convert to rad/s
        yaw_rate = math.radians(float(ang.z))

        # speed error
        if v_error_mode == "3d":
            v_error = float(v_ref) - v_3d
        else:
            v_error = float(v_ref) - v_xy

        # comfort metrics
        v_lon = self._v_lon(vx, vy, yaw)

        longitudinal_acceleration = None
        longitudinal_jerk = None
        yaw_acceleration = None

        if self._rows:
            prev = self._rows[-1]
            dt_eff = self._robust_dt(t_sim - prev.t_sim)

            v_lon_prev = self._v_lon(prev.vx, prev.vy, prev.yaw)
            longitudinal_acceleration = (v_lon - v_lon_prev) / dt_eff

            if prev.longitudinal_acceleration is not None:
                longitudinal_jerk = (longitudinal_acceleration - prev.longitudinal_acceleration) / dt_eff

            yaw_acceleration = (yaw_rate - prev.yaw_rate) / dt_eff

        row = LogRow(
            t_sim=t_sim,
            tick=self._tick,

            x=x, y=y, yaw=yaw,
            vx=vx, vy=vy, vz=vz,
            v_xy=v_xy, v_3d=v_3d,
            yaw_rate=yaw_rate,

            x_ref=float(ref["x_ref"]),
            y_ref=float(ref["y_ref"]),
            yaw_ref=float(ref["yaw_ref"]),
            v_ref=float(v_ref),

            cte=float(errs["cte"]),
            heading_error=float(errs["heading_error"]),
            kappa_ref=float(errs["kappa_ref"]),
            v_error=float(v_error),

            steer=float(steer),
            throttle=float(throttle),
            brake=float(brake),

            steer_rad=None if steer_rad is None else float(steer_rad),
            acc_cmd=None if acc_cmd is None else float(acc_cmd),

            compute_ms=None if compute_ms is None else float(compute_ms),
            status=str(status),

            sat_steer=self._sat_flag(float(steer)),
            sat_throttle=self._sat_flag(float(throttle)),
            sat_brake=self._sat_flag(float(brake)),

            longitudinal_acceleration=None if longitudinal_acceleration is None else float(longitudinal_acceleration),
            longitudinal_jerk=None if longitudinal_jerk is None else float(longitudinal_jerk),
            yaw_acceleration=None if yaw_acceleration is None else float(yaw_acceleration),
        )

        self._rows.append(row)
        self._tick += 1

    def save(self) -> None:
        """Write CSV + metadata JSON."""
        if not self._rows:
            print("⚠️ ExperimentLogger.save(): no rows to save.")
            return

        # CSV
        with open(self.out_csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(asdict(self._rows[0]).keys()))
            writer.writeheader()
            for r in self._rows:
                writer.writerow(asdict(r))

        # Metadata JSON
        meta_path = os.path.splitext(self.out_csv_path)[0] + "_meta.json"
        meta = dict(self.metadata)
        meta.update({
            "dt_nominal": self.dt,
            "rows": len(self._rows),
            "columns": list(asdict(self._rows[0]).keys()),
            "time_source": "world_snapshot" if (self.prefer_world_time and self.world is not None) else "perf_counter",
            "robust_dt": {
                "min_dt_ratio": self.min_dt_ratio,
                "cap_large_dt": self.cap_large_dt,
                "max_dt_ratio": self.max_dt_ratio,
                "rule": "dt_eff<min_dt_ratio*dt -> dt_nominal; else dt_eff (optionally capped if cap_large_dt=True)"
            },
            "comfort_definition": {
                "v_lon": "v_lon = cos(yaw)*vx + sin(yaw)*vy",
                "a_lon": "a_lon[k] = (v_lon[k] - v_lon[k-1]) / dt_eff",
                "j_lon": "j_lon[k] = (a_lon[k] - a_lon[k-1]) / dt_eff",
                "yaw_rate": "yaw_rate = deg2rad(ang_vel_z)",
                "yaw_acc": "yaw_acc[k] = (yaw_rate[k] - yaw_rate[k-1]) / dt_eff",
            }
        })

        with open(meta_path, "w", encoding="utf-8") as f:
            json.dump(meta, f, indent=2)

        print(f"✅ Saved log: {self.out_csv_path} (rows={len(self._rows)})")
        print(f"✅ Saved meta: {meta_path}")
