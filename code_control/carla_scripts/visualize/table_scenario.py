import argparse
import re
import math
from pathlib import Path
from typing import Dict, List

import numpy as np
import pandas as pd

# ============================================================
# CONFIG
# ============================================================
ROOT_DIR = Path(__file__).resolve().parents[3]
parser = argparse.ArgumentParser(description="Extract fixed-profile scenario metrics as CSV and LaTeX.")
parser.add_argument("--input-dir", type=Path, default=ROOT_DIR / "dataset/exp_scenarios")
parser.add_argument("--output-dir", type=Path, default=ROOT_DIR / "logs/tables")
parser.add_argument("--vmin", type=float, default=0.0)
parser.add_argument("--vmax", type=float, default=10.0)
args = parser.parse_args()
if not args.input_dir.is_dir() or not (math.isfinite(args.vmin) and math.isfinite(args.vmax) and 0 <= args.vmin <= args.vmax):
    parser.error("Require an existing --input-dir and finite speeds with 0 <= vmin <= vmax")
BASE_DIR = args.input_dir
WARMUP_S = 2.0
TARGET_PROFILE = (args.vmin, args.vmax)
ROUTES_ORDER = ["route9", "route16", "route31", "route49"]  # ajusta a los que tengas

# Mapeo de nombres internos (archivo) -> columnas del paper
CTRL_MAP = {
    "LQR": "LQR",
    "MPC_STANDARD": "NMPC",   # si en tu paper llamas NMPC a este controlador
    "MPC_ADAPTIVE": "A-NMPC", # <-- consistente con tu tabla (si usas A-MPC, cámbialo aquí y abajo)
    "DeePC": "DeePC",
}
PAPER_COL_ORDER = ["LQR", "NMPC", "A-NMPC", "DeePC"]

# Métricas de la tabla (nombre mostrado, clave resumen, lower_is_better)
METRICS = [
    ("CTE RMSE $\\downarrow$", "cte_rmse", True),
    ("Heading error RMSE [rad] $\\downarrow$", "heading_error_rmse", True),
    ("Speed error RMSE [m/s] $\\downarrow$", "v_error_rmse", True),
    ("Jerk RMS [m/s$^3$] $\\downarrow$", "longitudinal_jerk_rms", True),
    ("Yaw rate RMS [rad/s] $\\downarrow$", "yaw_rate_rms", True),
    ("Compute p95 [ms] $\\downarrow$", "compute_ms_p95", True),
]

# Formato de números por métrica (para LaTeX)
DECIMALS = {
    "cte_rmse": 3,
    "heading_error_rmse": 3,
    "v_error_rmse": 3,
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
    Formatos esperados:
      log_route16_DeePC_0.0_10.0.csv
      log_route31_MPC_ADAPTIVE_0.0_10.0.csv
      log_route9_MPC_STANDARD_3.5_10.0.csv
    """
    stem = csv_path.stem  # sin .csv
    # regex robusto: route + controller + vmin + vmax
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

def safe_numeric(s: pd.Series) -> np.ndarray:
    return pd.to_numeric(s, errors="coerce").dropna().to_numpy()

def rmse(x: np.ndarray) -> float:
    if len(x) == 0:
        return np.nan
    return float(np.sqrt(np.mean(np.square(x))))

def p95(x: np.ndarray) -> float:
    if len(x) == 0:
        return np.nan
    return float(np.percentile(x, 95))

def summarize_run(df: pd.DataFrame, warmup_s: float = 0.0) -> Dict[str, float]:
    """
    Yaw-rate RMS calculation:
      if "yaw_rate" in d.columns:
          out["yaw_rate_rms"] = rmse(safe_numeric(d["yaw_rate"]))
    """
    d = df.copy()

    # Algunas exportaciones pueden incluir una columna literal "..." (debug/truncado)
    if "..." in d.columns:
        d = d.drop(columns=["..."])

    # Warm-up
    if warmup_s > 0 and "t_sim" in d.columns:
        d = d[pd.to_numeric(d["t_sim"], errors="coerce") >= warmup_s].copy()

    out = {}

    # Tracking
    if "cte" in d.columns:
        out["cte_rmse"] = rmse(safe_numeric(d["cte"]))
    if "heading_error" in d.columns:
        out["heading_error_rmse"] = rmse(safe_numeric(d["heading_error"]))
    if "v_error" in d.columns:
        out["v_error_rmse"] = rmse(safe_numeric(d["v_error"]))

    # Confort
    if "longitudinal_jerk" in d.columns:
        out["longitudinal_jerk_rms"] = rmse(safe_numeric(d["longitudinal_jerk"]))

    # Dinámica lateral (RMS of the recorded yaw rate)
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
    Calcula mean rank (1 = mejor) sobre todas las filas de métricas y escenarios.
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
    return float(np.mean(ranks)) if ranks else np.nan

# ============================================================
# LOAD ALL CSVs
# ============================================================
records = []

for csv_file in sorted(BASE_DIR.glob("log_route*.csv")):
    try:
        meta = parse_filename(csv_file)

        # Solo controladores que queremos en la tabla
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
    raise RuntimeError(f"No se encontraron CSVs válidos en {BASE_DIR}")

# ============================================================
# FILTER FOR SCENARIO TABLE (fixed speed profile)
# ============================================================
vmin_target, vmax_target = TARGET_PROFILE
df_tbl = summary_df[
    (summary_df["vmin"].round(1) == round(vmin_target, 1)) &
    (summary_df["vmax"].round(1) == round(vmax_target, 1))
].copy()
if df_tbl.empty:
    raise RuntimeError(f"No runs match speed profile {TARGET_PROFILE} in {BASE_DIR}")

# Si ROUTES_ORDER incluye rutas no presentes, las ignoramos
routes_present = [r for r in ROUTES_ORDER if r in set(df_tbl["route"].unique())]
if not routes_present:
    # fallback: orden natural por número de route
    routes_present = sorted(df_tbl["route"].unique(), key=lambda x: int(re.findall(r"\d+", x)[0]))

# ============================================================
# BUILD LATEX TABLE
# ============================================================
def build_latex_scenario_table(df_table: pd.DataFrame, routes_order: List[str]) -> str:
    lines = []
    ranking_rows = []  # para mean rank final

    lines.append(r"% =========================")
    lines.append(r"% TABLA ESTILO ""SECCIONES POR ESCENARIO""")
    lines.append(r"% =========================")
    lines.append(r"\begin{table}[t]")
    lines.append(r"\centering")
    lines.append(r"\caption{Comparison of controllers across CARLA scenarios.}")
    lines.append(r"\label{tab:scenario_blocks}")
    lines.append(r"\renewcommand{\arraystretch}{1.12}")
    lines.append(r"\setlength{\tabcolsep}{7pt}")
    lines.append("")
    lines.append(r"\begin{threeparttable}")
    lines.append(r"\begin{tabular}{lcccc}")
    lines.append(r"\toprule")
    lines.append(r"\textbf{Metrics} & \textbf{LQR} & \textbf{NMPC} & \textbf{A-NMPC} & \textbf{DeePC} \\")
    lines.append(r"\midrule")
    lines.append("")

    for i, route in enumerate(routes_order, start=1):
        sub = df_table[df_table["route"] == route].copy()
        if sub.empty:
            continue

        # Pivot por controlador (una fila por controlador)
        by_ctrl = {}
        for ctrl in PAPER_COL_ORDER:
            s = sub[sub["controller_paper"] == ctrl]
            by_ctrl[ctrl] = s.iloc[0].to_dict() if not s.empty else {}

        lines.append(
            rf"\multicolumn{{5}}{{l}}{{\textit{{Scenario {i} ({route}), speed profile: {TARGET_PROFILE[0]:.1f}--{TARGET_PROFILE[1]:.1f} m/s}}}} \\"
        )
        lines.append(r"\cmidrule(lr){1-5}")

        for metric_label, metric_key, lower_better in METRICS:
            vals = {ctrl: by_ctrl.get(ctrl, {}).get(metric_key, np.nan) for ctrl in PAPER_COL_ORDER}

            valid_vals = [v for v in vals.values() if pd.notna(v)]
            best = min(valid_vals) if (valid_vals and lower_better) else (max(valid_vals) if valid_vals else None)

            row_cells = [metric_label]
            for ctrl in PAPER_COL_ORDER:
                v = vals.get(ctrl, np.nan)
                txt = fmt_val(v, metric_key)
                if pd.notna(v) and best is not None and abs(v - best) < 1e-12:
                    txt = r"\textbf{" + txt + "}"
                row_cells.append(txt)

            lines.append(" & ".join(row_cells) + r" \\")
            ranking_rows.append({"metric_key": metric_key, "values": vals})

        lines.append(r"\midrule")
        lines.append("")

    # (Opcional) Fila final: mean rank
    mean_ranks = {ctrl: rank_mean_for_controller(ranking_rows, ctrl) for ctrl in PAPER_COL_ORDER}
    valid_mr = [v for v in mean_ranks.values() if pd.notna(v)]
    best_mr = min(valid_mr) if valid_mr else None

    mr_cells = [r"\textbf{Overall (mean rank) $\downarrow$}"]
    for ctrl in PAPER_COL_ORDER:
        v = mean_ranks[ctrl]
        txt = fmt_val(v, "mean_rank")
        if pd.notna(v) and best_mr is not None and abs(v - best_mr) < 1e-12:
            txt = r"\textbf{" + txt + "}"
        mr_cells.append(txt)

    # Si quieres incluir la fila overall, descomenta:
    # lines.append(" & ".join(mr_cells) + r" \\")
    # lines.append(r"\midrule")

    lines.append(r"\bottomrule")
    lines.append(r"\end{tabular}")
    lines.append("")
    lines.append(r"\begin{tablenotes}[flushleft]")
    lines.append(r"\footnotesize")
    lines.append(
        rf"\item \parbox{{\linewidth}}{{Best value in each row is shown in \textbf{{bold}}. "
        rf"Metrics are computed after a {WARMUP_S:.0f}\,s warm-up period. "
        r"CTE = cross-track error; Compute p95 = 95th percentile of controller computation time.}}"
    )
    lines.append(r"\end{tablenotes}")
    lines.append(r"\end{threeparttable}")
    lines.append(r"\end{table}")

    return "\n".join(lines)

latex_table = build_latex_scenario_table(df_tbl, routes_present)

# ============================================================
# OUTPUTS
# ============================================================
print("\n=== Summary rows used for table ===")
cols_preview = ["route", "controller_raw", "controller_paper", "vmin", "vmax"] + [m[1] for m in METRICS]
cols_preview = [c for c in cols_preview if c in df_tbl.columns]
print(
    df_tbl[df_tbl["route"].isin(routes_present)][cols_preview]
    .sort_values(["route", "controller_paper"])
    .to_string(index=False)
)

print("\n\n=== LaTeX table ===\n")
print(latex_table)

# Guardar a archivo
out_dir = args.output_dir
out_dir.mkdir(parents=True, exist_ok=True)
df_tbl.to_csv(out_dir / "scenario_summary.csv", index=False)
out_path = out_dir / f"table_scenarios_route_profile_{TARGET_PROFILE[0]:g}_{TARGET_PROFILE[1]:g}.tex"
out_path.write_text(latex_table, encoding="utf-8")
print(f"\n[OK] LaTeX guardado en: {out_path}")
