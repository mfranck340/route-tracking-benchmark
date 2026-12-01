import argparse
import re
import math
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import pandas as pd

# ============================================================
# CONFIG
# ============================================================
ROOT_DIR = Path(__file__).resolve().parents[3]
parser = argparse.ArgumentParser(description="Extract speed-profile metrics as CSV and LaTeX.")
parser.add_argument("--input-dir", type=Path, default=ROOT_DIR / "dataset/exp_velocity")
parser.add_argument("--output-dir", type=Path, default=ROOT_DIR / "logs/tables")
parser.add_argument("--route", type=int, default=16)
args = parser.parse_args()
if not args.input_dir.is_dir() or args.route < 0:
    parser.error("Require an existing --input-dir and a nonnegative --route")
BASE_DIR = args.input_dir
WARMUP_S = 2.0
TARGET_ROUTE = f"route{args.route}"

# Orden de perfiles que quieres mostrar en la tabla
# (vmin, vmax)
SPEED_PROFILES_ORDER = [
    (0.0, 10.0),
    (3.5, 10.0),
    (5.0, 5.0),
    (5.0, 10.0),
    (10.0, 10.0),
]

# Mapeo nombres archivo -> nombres paper
CTRL_MAP = {
    "LQR": "LQR",
    "MPC_STANDARD": "NMPC",   # cambia a "MPC" si prefieres
    "MPC_ADAPTIVE": "A-NMPC",
    "DeePC": "DeePC",
}
PAPER_COL_ORDER = ["LQR", "NMPC", "A-NMPC", "DeePC"]

# Métricas de la tabla (nombre mostrado, clave resumen, lower_is_better)
# He puesto una versión recortada (sin heading error) for the speed-profile comparison.
METRICS = [
    ("Speed error RMSE [m/s] $\\downarrow$", "v_error_rmse", True),
    ("Speed error p95 [m/s] $\\downarrow$", "v_error_p95", True),
    ("CTE RMSE [m] $\\downarrow$", "cte_rmse", True),
    ("Jerk RMS [m/s$^3$] $\\downarrow$", "longitudinal_jerk_rms", True),
    ("Yaw rate RMS [rad/s] $\\downarrow$", "yaw_rate_rms", True),
    ("Compute p95 [ms] $\\downarrow$", "compute_ms_p95", True),
]

# Si quieres versión aún más compacta, usa esto:
# METRICS = [
#     ("Speed error RMSE [m/s] $\\downarrow$", "v_error_rmse", True),
#     ("CTE RMSE [m] $\\downarrow$", "cte_rmse", True),
#     ("Jerk RMS [m/s$^3$] $\\downarrow$", "longitudinal_jerk_rms", True),
#     ("Compute p95 [ms] $\\downarrow$", "compute_ms_p95", True),
# ]

DECIMALS = {
    "v_error_rmse": 3,
    "v_error_p95": 3,
    "cte_rmse": 3,
    "heading_error_rmse": 3,
    "longitudinal_jerk_rms": 3,
    "yaw_rate_rms": 3,
    "compute_ms_p95": 1,
    "mean_rank": 2,
}

# ============================================================
# HELPERS
# ============================================================
def parse_filename(csv_path: Path) -> Dict:
    """
    Ejemplos:
      log_route16_DeePC_0.0_10.0.csv
      log_route16_MPC_ADAPTIVE_5.0_10.0.csv
      log_route16_MPC_STANDARD_10.0_10.0.csv
    """
    stem = csv_path.stem
    m = re.match(r"^log_(route\d+)_(.+)_(-?\d+(?:\.\d+)?)_(-?\d+(?:\.\d+)?)$", stem)
    if not m:
        raise ValueError(f"Nombre no reconocido: {csv_path.name}")
    route, controller, vmin, vmax = m.groups()
    return {
        "route": route,
        "controller_raw": controller,
        "vmin": float(vmin),
        "vmax": float(vmax),
        "speed_profile": f"{float(vmin):.1f}_{float(vmax):.1f}",
    }

def safe_numeric(series: pd.Series) -> np.ndarray:
    return pd.to_numeric(series, errors="coerce").dropna().to_numpy()

def rmse(x: np.ndarray) -> float:
    if len(x) == 0:
        return np.nan
    return float(np.sqrt(np.mean(np.square(x))))

def p95_abs(x: np.ndarray) -> float:
    if len(x) == 0:
        return np.nan
    return float(np.percentile(np.abs(x), 95))

def p95(x: np.ndarray) -> float:
    if len(x) == 0:
        return np.nan
    return float(np.percentile(x, 95))

def summarize_run(df: pd.DataFrame, warmup_s: float = 0.0) -> Dict[str, float]:
    d = df.copy()

    if "..." in d.columns:
        d = d.drop(columns=["..."])

    # Warm-up por t_sim
    if warmup_s > 0 and "t_sim" in d.columns:
        t = pd.to_numeric(d["t_sim"], errors="coerce")
        d = d[t >= warmup_s].copy()

    out = {}

    # Tracking lateral / angular / velocidad
    if "cte" in d.columns:
        out["cte_rmse"] = rmse(safe_numeric(d["cte"]))

    if "heading_error" in d.columns:
        out["heading_error_rmse"] = rmse(safe_numeric(d["heading_error"]))

    if "v_error" in d.columns:
        ve = safe_numeric(d["v_error"])
        out["v_error_rmse"] = rmse(ve)
        out["v_error_p95"] = p95_abs(ve)   # p95 del error absoluto (robusto)

    # Confort
    if "longitudinal_jerk" in d.columns:
        out["longitudinal_jerk_rms"] = rmse(safe_numeric(d["longitudinal_jerk"]))

    # Dinámica lateral
    if "yaw_rate" in d.columns:
        out["yaw_rate_rms"] = rmse(safe_numeric(d["yaw_rate"]))

    # Cómputo
    if "compute_ms" in d.columns:
        out["compute_ms_p95"] = p95(safe_numeric(d["compute_ms"]))

    return out

def fmt_val(val: float, metric_key: str) -> str:
    if val is None or (isinstance(val, float) and (math.isnan(val) or math.isinf(val))):
        return "--"
    nd = DECIMALS.get(metric_key, 3)
    return f"{val:.{nd}f}"

def rank_mean_for_controller(rows_for_ranking: List[Dict], controller: str) -> float:
    """
    rows_for_ranking: lista de dicts:
      {"metric_key": ..., "values": {"LQR": x, "NMPC": y, ...}}
    Rank simple ascendente (1 = mejor).
    """
    ranks = []
    for row in rows_for_ranking:
        vals = row["values"]
        valid = [(c, vals.get(c)) for c in PAPER_COL_ORDER if pd.notna(vals.get(c, np.nan))]
        if len(valid) < 2:
            continue
        sorted_valid = sorted(valid, key=lambda t: t[1])  # lower is better
        for idx, (c, _) in enumerate(sorted_valid, start=1):
            if c == controller:
                ranks.append(idx)
                break
    if not ranks:
        return np.nan
    return float(np.mean(ranks))

# ============================================================
# LOAD ALL CSVs
# ============================================================
records = []

for csv_file in sorted(BASE_DIR.glob("log_route*.csv")):
    try:
        meta = parse_filename(csv_file)

        if meta["route"] != TARGET_ROUTE:
            continue

        if meta["controller_raw"] not in CTRL_MAP:
            continue

        df = pd.read_csv(csv_file)
        summ = summarize_run(df, warmup_s=WARMUP_S)

        records.append({
            "file": csv_file.name,
            **meta,
            "controller_paper": CTRL_MAP[meta["controller_raw"]],
            **summ
        })

    except Exception as e:
        print(f"[WARN] {csv_file.name}: {e}")

summary_df = pd.DataFrame(records)

if summary_df.empty:
    raise RuntimeError(f"No se encontraron CSV válidos para {TARGET_ROUTE} en {BASE_DIR}")

# ============================================================
# FILTER & ORDER PROFILES
# ============================================================
profiles_present = set((round(r["vmin"], 1), round(r["vmax"], 1)) for _, r in summary_df.iterrows())
profiles_order = [p for p in SPEED_PROFILES_ORDER if p in profiles_present]

if not profiles_order:
    # fallback automático por orden numérico
    profiles_order = sorted(
        list(profiles_present),
        key=lambda t: (t[0], t[1])
    )

# ============================================================
# BUILD LATEX TABLE
# ============================================================
def build_latex_speed_profile_table(df_table: pd.DataFrame, route: str, profiles_order: List[Tuple[float, float]]) -> str:
    lines = []
    ranking_rows = []  # filas de métricas para mean rank global

    lines.append(r"% =========================")
    lines.append(r"% TABLA: MISMA RUTA, DISTINTOS PERFILES DE VELOCIDAD")
    lines.append(r"% =========================")
    lines.append(r"\begin{table}[t]")
    lines.append(r"\centering")
    lines.append(rf"\caption{{Controller comparison on a fixed route under different speed profiles ({route}). Lower is better ($\downarrow$) unless otherwise indicated.}}")
    lines.append(r"\label{tab:speed_profiles}")
    lines.append(r"\renewcommand{\arraystretch}{1.12}")
    lines.append(r"\setlength{\tabcolsep}{7pt}")
    lines.append("")
    lines.append(r"\begin{threeparttable}")
    lines.append(r"\begin{tabular}{lcccc}")
    lines.append(r"\toprule")
    lines.append(r"\textbf{Metrics} & \textbf{LQR} & \textbf{NMPC} & \textbf{A-NMPC} & \textbf{DeePC} \\")
    lines.append(r"\midrule")
    lines.append("")

    for i, (vmin, vmax) in enumerate(profiles_order, start=1):
        sub = df_table[
            (df_table["route"] == route) &
            (df_table["vmin"].round(1) == round(vmin, 1)) &
            (df_table["vmax"].round(1) == round(vmax, 1))
        ].copy()

        if sub.empty:
            continue

        by_ctrl = {}
        for ctrl in PAPER_COL_ORDER:
            s = sub[sub["controller_paper"] == ctrl]
            if s.empty:
                by_ctrl[ctrl] = {}
            else:
                # si hubiese múltiples repeticiones, aquí podrías hacer promedio; por ahora cogemos la primera
                by_ctrl[ctrl] = s.iloc[0].to_dict()

        lines.append(rf"\multicolumn{{5}}{{l}}{{\textit{{Speed profile {i}: {vmin:.1f}--{vmax:.1f} m/s ({route})}}}} \\")
        lines.append(r"\cmidrule(lr){1-5}")

        for metric_label, metric_key, lower_better in METRICS:
            vals = {ctrl: by_ctrl.get(ctrl, {}).get(metric_key, np.nan) for ctrl in PAPER_COL_ORDER}
            valid_vals = [v for v in vals.values() if pd.notna(v)]

            if not valid_vals:
                # fila vacía
                row_cells = [metric_label] + ["--"] * len(PAPER_COL_ORDER)
                lines.append(" & ".join(row_cells) + r" \\")
                continue

            best = min(valid_vals) if lower_better else max(valid_vals)

            row_cells = [metric_label]
            for ctrl in PAPER_COL_ORDER:
                v = vals.get(ctrl, np.nan)
                txt = fmt_val(v, metric_key)
                if pd.notna(v) and abs(v - best) < 1e-12:
                    txt = r"\textbf{" + txt + "}"
                row_cells.append(txt)

            lines.append(" & ".join(row_cells) + r" \\")
            ranking_rows.append({"metric_key": metric_key, "values": vals})

        lines.append(r"\midrule")
        lines.append("")

    # Fila final gris: mean rank
    mean_ranks = {ctrl: rank_mean_for_controller(ranking_rows, ctrl) for ctrl in PAPER_COL_ORDER}
    valid_mr = [v for v in mean_ranks.values() if pd.notna(v)]
    best_mr = min(valid_mr) if valid_mr else None

    mr_cells = [r"\rowcolor{lightgrayrow}" + "\n" + r"\textbf{Overall (mean rank) $\downarrow$}"]
    for ctrl in PAPER_COL_ORDER:
        v = mean_ranks.get(ctrl, np.nan)
        txt = "--" if pd.isna(v) else f"{v:.2f}"
        if pd.notna(v) and best_mr is not None and abs(v - best_mr) < 1e-12:
            txt = r"\textbf{" + txt + "}"
        mr_cells.append(txt)

    lines.append(" & ".join(mr_cells) + r" \\")
    lines.append(r"\bottomrule")
    lines.append(r"\end{tabular}")
    lines.append("")
    lines.append(r"\begin{tablenotes}[flushleft]")
    lines.append(r"\footnotesize")
    lines.append(rf"\item Fixed scenario: {route}. Best value in each row is shown in \textbf{{bold}}.")
    lines.append(rf"\item Metrics are computed after a {WARMUP_S:.0f}\,s warm-up period.")
    lines.append(r"\item CTE = cross-track error; p95 = 95th percentile.")
    lines.append(r"\end{tablenotes}")
    lines.append(r"\end{threeparttable}")
    lines.append(r"\end{table}")

    return "\n".join(lines)

latex_table = build_latex_speed_profile_table(summary_df, TARGET_ROUTE, profiles_order)

# ============================================================
# OUTPUTS
# ============================================================
print("\n=== Summary rows used for table ===")
preview_cols = [
    "route", "controller_raw", "controller_paper", "vmin", "vmax",
    "v_error_rmse", "v_error_p95", "cte_rmse",
    "longitudinal_jerk_rms", "yaw_rate_rms", "compute_ms_p95"
]
preview_cols = [c for c in preview_cols if c in summary_df.columns]
print(
    summary_df[preview_cols]
    .sort_values(["vmin", "vmax", "controller_paper"])
    .to_string(index=False)
)

print("\n\n=== LaTeX table ===\n")
print(latex_table)

# Guardar .tex
out_dir = args.output_dir
out_dir.mkdir(parents=True, exist_ok=True)
summary_df.to_csv(out_dir / "speed_profiles_summary.csv", index=False)
out_path = out_dir / f"table_speed_profiles_{TARGET_ROUTE}.tex"
out_path.write_text(latex_table, encoding="utf-8")
print(f"\n[OK] LaTeX guardado en: {out_path}")
