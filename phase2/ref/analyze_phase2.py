"""
FlyAttitude Phase-2 Verification Metrics Analyzer & Plot Generator.
Reads:
  - results/pcmac_test_results.csv
  - results/nav_scenarios_summary.csv (optional)
  - reports/impl_utilization.rpt, impl_utilization_hier.rpt, impl_timing.rpt, impl_power.rpt (optional)
Generates:
  - plots/pcmac_error_analysis.png
  - results/phase2_summary_report.txt
"""

import csv
import os
import re
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def parse_kv_error(err_str):
    vals = {}
    for m in re.finditer(r"([a-zA-Z]+)=([0-9.eE+-]+)", err_str):
        try:
            vals[m.group(1)] = float(m.group(2))
        except ValueError:
            pass
    return vals


def main():
    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    results_dir = os.path.join(base, "results")
    plots_dir = os.path.join(base, "plots")
    reports_dir = os.path.join(base, "reports")
    os.makedirs(results_dir, exist_ok=True)
    os.makedirs(plots_dir, exist_ok=True)

    pcmac_csv = os.path.join(results_dir, "pcmac_test_results.csv")
    if not os.path.exists(pcmac_csv):
        raise FileNotFoundError(f"Missing {pcmac_csv}. Run tb_pcmac_verif first.")

    rows = []
    with open(pcmac_csv, "r", newline="") as f:
        for r in csv.DictReader(f):
            rows.append(r)

    cat_stats = defaultdict(lambda: {"total": 0, "pass": 0, "fail": 0})
    rot_ex, rot_ey = [], []
    vec_ang, vec_mag = [], []

    for r in rows:
        cat = r["category"]
        cat_stats[cat]["total"] += 1
        if r["status"] == "PASS":
            cat_stats[cat]["pass"] += 1
        else:
            cat_stats[cat]["fail"] += 1

        if cat == "CORDIC_ROT":
            kv = parse_kv_error(r["error_metric"])
            if "ex" in kv and "ey" in kv:
                rot_ex.append(kv["ex"])
                rot_ey.append(kv["ey"])
        elif cat == "CORDIC_VEC":
            kv = parse_kv_error(r["error_metric"])
            if "ang" in kv and "mag" in kv:
                vec_ang.append(kv["ang"])
                vec_mag.append(kv["mag"])

    # Plot P(32,2) CORDIC Rotation & Vectoring Error Distributions
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5))
    if rot_ex:
        rot_max = [max(a, b) for a, b in zip(rot_ex, rot_ey)]
        axes[0].hist([np.log10(max(x, 1e-12)) for x in rot_max], bins=16, color="#1f77b4", edgecolor="black", alpha=0.85)
        axes[0].set_title(f"P(32,2) CORDIC Rotation Max |x,y| Error\n(max={max(rot_max):.3e})")
        axes[0].set_xlabel("log10(Absolute Error)")
        axes[0].set_ylabel("Test Case Count")
        axes[0].grid(True, alpha=0.3)

    if vec_ang:
        axes[1].hist([np.log10(max(x, 1e-12)) for x in vec_ang], bins=16, color="#2ca02c", edgecolor="black", alpha=0.85)
        axes[1].set_title(f"P(32,2) CORDIC Vectoring Angle Error\n(max={max(vec_ang):.3e} rad)")
        axes[1].set_xlabel("log10(Absolute Angle Error [rad])")
        axes[1].set_ylabel("Test Case Count")
        axes[1].grid(True, alpha=0.3)

    fig.suptitle("FlyAttitude Phase-2: Unified P-CMAC Posit(32,2) Numerical Accuracy")
    fig.tight_layout()
    plot_path = os.path.join(plots_dir, "pcmac_error_analysis.png")
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)

    # Assemble summary report
    lines = []
    lines.append("============================================================================")
    lines.append(" FLYATTITUDE PHASE-2 VERIFICATION & IMPLEMENTATION REPORT (P(32,2) P-CMAC)")
    lines.append("============================================================================")
    lines.append("")
    lines.append("1. P-CMAC RTL & Coprocessor Verification (tb_pcmac_verif.v):")
    tot_all = sum(v["total"] for v in cat_stats.values())
    pass_all = sum(v["pass"] for v in cat_stats.values())
    fail_all = sum(v["fail"] for v in cat_stats.values())
    for cat, st in cat_stats.items():
        lines.append(f"  - {cat:<16}: {st['pass']}/{st['total']} PASS (fail={st['fail']})")
    lines.append(f"  -> TOTAL           : {pass_all}/{tot_all} PASS (fail={fail_all})")
    if rot_ex:
        rot_max = [max(a, b) for a, b in zip(rot_ex, rot_ey)]
        lines.append(f"  - CORDIC ROT Error : max={max(rot_max):.4e}, mean={np.mean(rot_max):.4e}")
    if vec_ang:
        lines.append(f"  - CORDIC VEC Angle : max={max(vec_ang):.4e} rad, mean={np.mean(vec_ang):.4e} rad")
        lines.append(f"  - CORDIC VEC Mag   : max={max(vec_mag):.4e}, mean={np.mean(vec_mag):.4e}")

    # Navigation scenarios
    nav_csv = os.path.join(results_dir, "nav_scenarios_summary.csv")
    if os.path.exists(nav_csv):
        lines.append("")
        lines.append("2. CubeSat Navigation State-Correction Scenarios (nav_sim.py):")
        with open(nav_csv, "r", newline="") as f:
            for r in csv.DictReader(f):
                lines.append(
                    f"  - [{r['passed']}] {r['scenario_id']:<12} | pos_rmse={float(r['pos_rmse_m']):7.3f}m "
                    f"| vel_rmse={float(r['vel_rmse_mps']):6.3f}m/s | att_rmse={float(r['att_rmse_deg']):6.3f}deg "
                    f"| rej={r['rejected_samples']}"
                )

    # Vivado Implementation Metrics (if available)
    impl_util = os.path.join(reports_dir, "impl_utilization.rpt")
    impl_time = os.path.join(reports_dir, "impl_timing.rpt")
    impl_pow  = os.path.join(reports_dir, "impl_power.rpt")
    if os.path.exists(impl_util):
        lines.append("")
        lines.append("3. Vivado Implementation Summary (xc7s50csga324-1):")
        with open(impl_util, "r", errors="ignore") as f:
            txt = f.read()
        for pat in [r"\|\s*Slice LUTs\s*\|\s*[^\|]+\|[^\|]+\|[^\|]+\|[^\|]+\|",
                    r"\|\s*Slice Registers\s*\|\s*[^\|]+\|[^\|]+\|[^\|]+\|[^\|]+\|",
                    r"\|\s*Block RAM Tile\s*\|\s*[^\|]+\|[^\|]+\|[^\|]+\|[^\|]+\|",
                    r"\|\s*DSPs\s*\|\s*[^\|]+\|[^\|]+\|[^\|]+\|[^\|]+\|"]:
            m = re.search(pat, txt)
            if m:
                lines.append("  " + m.group(0).strip())
    if os.path.exists(impl_time):
        with open(impl_time, "r", errors="ignore") as f:
            txt = f.read()
        m = re.search(r"Design Timing Summary[\s\S]{0,600}", txt)
        if m:
            lines.append("  [Timing Extract]:")
            for ln in m.group(0).splitlines()[:14]:
                if ln.strip():
                    lines.append("    " + ln)
    if os.path.exists(impl_pow):
        with open(impl_pow, "r", errors="ignore") as f:
            txt = f.read()
        for pat in [r"\|\s*Total On-Chip Power \(W\)\s*\|\s*[^\|]+\|",
                    r"\|\s*Dynamic \(W\)\s*\|\s*[^\|]+\|",
                    r"\|\s*Device Static \(W\)\s*\|\s*[^\|]+\|"]:
            m = re.search(pat, txt)
            if m:
                lines.append("  " + m.group(0).strip())

    rpt_path = os.path.join(results_dir, "phase2_summary_report.txt")
    with open(rpt_path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"\nSaved plot to {plot_path}")
    print(f"Saved report to {rpt_path}")


if __name__ == "__main__":
    main()
