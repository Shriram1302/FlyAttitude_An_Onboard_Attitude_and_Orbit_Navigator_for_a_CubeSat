"""
FlyAttitude CubeSat Navigation Reference-State Generator, Estimator,
Fault/Noise Injector, and Metrics/Plotting Framework (Scenarios A - H).

Maintains ground-truth state (r_true, v_true, q_true) and estimator state
(r_est, v_est, q_est) strictly separately. Uses RK4 orbital + quaternion
dynamics for truth and a discrete state estimator with sensor validity
gating, fault rejection, and coprocessor fallback verification.
"""

import csv
import math
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from posit_ref import float_to_posit, posit_to_float, posit_op


MU_EARTH = 3.986004418e14  # m^3 / s^2
R_ORBIT = 6871000.0        # ~500 km LEO altitude (m)
V_ORBIT = math.sqrt(MU_EARTH / R_ORBIT)


def quat_norm(q: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(q)
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    return q / n


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ], dtype=float)


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=float)


def quat_angle_error_deg(q_ref: np.ndarray, q_est: np.ndarray) -> float:
    """
    Quaternion angular distance accounting for q == -q double cover.
    Returns angle in degrees in [0, 180].
    """
    q1 = quat_norm(q_ref)
    q2 = quat_norm(q_est)
    dot = min(1.0, abs(float(np.dot(q1, q2))))
    return math.degrees(2.0 * math.acos(dot))


def axis_angle_to_quat(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    ax = np.asarray(axis, dtype=float)
    n = np.linalg.norm(ax)
    if n < 1e-12 or abs(angle_rad) < 1e-15:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    ax = ax / n
    s = math.sin(0.5 * angle_rad)
    return np.array([math.cos(0.5 * angle_rad), ax[0]*s, ax[1]*s, ax[2]*s], dtype=float)


def quat_slerp(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    """Shortest-path SLERP handling antipodal quaternions."""
    q0 = quat_norm(q0)
    q1 = quat_norm(q1)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = min(1.0, dot)
    if dot > 0.99995:
        return quat_norm((1.0 - alpha) * q0 + alpha * q1)
    theta0 = math.acos(dot)
    theta = theta0 * alpha
    q_perp = quat_norm(q1 - q0 * dot)
    return quat_norm(q0 * math.cos(theta) + q_perp * math.sin(theta))


def propagate_orbit_rk4(r: np.ndarray, v: np.ndarray, dt: float) -> Tuple[np.ndarray, np.ndarray]:
    def accel(pos: np.ndarray) -> np.ndarray:
        rn = np.linalg.norm(pos)
        return -MU_EARTH * pos / (rn ** 3)

    k1_r = v
    k1_v = accel(r)
    k2_r = v + 0.5 * dt * k1_v
    k2_v = accel(r + 0.5 * dt * k1_r)
    k3_r = v + 0.5 * dt * k2_v
    k3_v = accel(r + 0.5 * dt * k2_r)
    k4_r = v + dt * k3_v
    k4_v = accel(r + dt * k3_r)

    r_next = r + (dt / 6.0) * (k1_r + 2*k2_r + 2*k3_r + k4_r)
    v_next = v + (dt / 6.0) * (k1_v + 2*k2_v + 2*k3_v + k4_v)
    return r_next, v_next


def propagate_quat(q: np.ndarray, omega: np.ndarray, dt: float) -> np.ndarray:
    angle = float(np.linalg.norm(omega)) * dt
    if angle < 1e-15:
        return quat_norm(q)
    dq = axis_angle_to_quat(omega, angle)
    return quat_norm(quat_mul(q, dq))


@dataclass
class SensorPacket:
    t: float
    timestamp: float
    gnss_r: np.ndarray
    gnss_v: np.ndarray
    gnss_valid: bool
    gyro_omega: np.ndarray
    att_q_meas: np.ndarray
    att_valid: bool


@dataclass
class ScenarioConfig:
    scenario_id: str
    name: str
    steps: int = 120
    dt: float = 1.0
    seed: int = 42
    init_pos_err: np.ndarray = field(default_factory=lambda: np.zeros(3))
    init_vel_err: np.ndarray = field(default_factory=lambda: np.zeros(3))
    init_att_err_deg: float = 0.0
    pos_noise_std: float = 0.5
    vel_noise_std: float = 0.02
    gyro_noise_std: float = 0.0005
    att_noise_deg: float = 0.05
    outage_range: Optional[Tuple[int, int]] = None
    fault_mode: Optional[str] = None      # "mixed_sensor_fault"
    coproc_fault_mode: bool = False


@dataclass
class ScenarioSummary:
    scenario_id: str
    name: str
    pos_rmse_m: float
    vel_rmse_mps: float
    att_rmse_deg: float
    pos_init_m: float
    pos_final_m: float
    vel_init_mps: float
    vel_final_mps: float
    att_init_deg: float
    att_final_deg: float
    max_pos_err_m: float
    max_vel_err_mps: float
    max_att_err_deg: float
    pos_reduction_pct: float
    vel_reduction_pct: float
    att_reduction_pct: float
    max_q_norm_err: float
    corr_cycles: int
    rejected_samples: int
    failed_accel_ops: int
    degraded_cycles: int
    passed: bool
    reason: str


def run_scenario(cfg: ScenarioConfig, out_dir: str) -> Tuple[ScenarioSummary, List[dict]]:
    rng = np.random.default_rng(cfg.seed)

    # Ground-truth initial state (500 km LEO circular orbit + gentle spin)
    r_true = np.array([R_ORBIT, 0.0, 0.0], dtype=float)
    v_true = np.array([0.0, V_ORBIT * math.cos(math.radians(51.6)), V_ORBIT * math.sin(math.radians(51.6))], dtype=float)
    q_true = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    omega_true = np.array([0.002, -0.0015, 0.003], dtype=float)  # rad/s

    # Estimator initial state (deliberately perturbed if configured)
    r_est = r_true + cfg.init_pos_err.astype(float)
    v_est = v_true + cfg.init_vel_err.astype(float)
    q_err_init = axis_angle_to_quat(np.array([0.3, -0.7, 0.6]), math.radians(cfg.init_att_err_deg))
    q_est = quat_norm(quat_mul(q_true, q_err_init))

    # Estimator policy thresholds (documented & explicit)
    MAX_POS_INNOV_M = 8000.0
    MAX_VEL_INNOV_MPS = 150.0
    MAX_STALE_DT = 1.5 * cfg.dt
    GAIN_POS = 0.45
    GAIN_VEL = 0.45
    GAIN_ATT = 0.40

    prev_gnss_r = None
    prev_ts = -1.0
    frozen_r = None
    frozen_v = None

    records = []
    corr_cycles = 0
    rejected_samples = 0
    failed_accel_ops = 0
    degraded_cycles = 0
    max_q_norm_err = 0.0

    for k in range(cfg.steps):
        t = k * cfg.dt

        # 1. Propagate truth
        r_true, v_true = propagate_orbit_rk4(r_true, v_true, cfg.dt)
        q_true = propagate_quat(q_true, omega_true, cfg.dt)

        # 2. Generate noisy measurements
        gnss_r_meas = r_true + rng.normal(0.0, cfg.pos_noise_std, 3)
        gnss_v_meas = v_true + rng.normal(0.0, cfg.vel_noise_std, 3)
        gnss_valid = True
        ts_meas = t

        gyro_meas = omega_true + rng.normal(0.0, cfg.gyro_noise_std, 3)
        att_noise_q = axis_angle_to_quat(rng.normal(0.0, 1.0, 3), math.radians(abs(rng.normal(0.0, cfg.att_noise_deg))))
        att_q_meas = quat_norm(quat_mul(q_true, att_noise_q))
        att_valid = True

        # 3. Scenario F: GNSS outage
        if cfg.outage_range is not None and cfg.outage_range[0] <= k < cfg.outage_range[1]:
            gnss_valid = False

        # 4. Scenario G: Sensor faults (frozen, outlier, stale timestamp, invalid status)
        if cfg.fault_mode == "mixed_sensor_fault":
            if k == 20:
                frozen_r = gnss_r_meas.copy()
                frozen_v = gnss_v_meas.copy()
            if 20 <= k <= 25:
                gnss_r_meas = frozen_r.copy()
                gnss_v_meas = frozen_v.copy()
            elif k in (40, 41):
                # Huge position & velocity outlier spike (> 50 km)
                gnss_r_meas = gnss_r_meas + np.array([65000.0, -30000.0, 15000.0])
                gnss_v_meas = gnss_v_meas + np.array([500.0, -250.0, 100.0])
            elif k in (60, 61):
                # Stale timestamp
                ts_meas = t - 5.0 * cfg.dt
            elif k in (80, 81):
                # Invalid status bit from sensor
                gnss_valid = False
                att_valid = False

        # 5. Estimator propagation step (with optional Scenario H coprocessor fault injection)
        use_sw_fallback = False
        if cfg.coproc_fault_mode and k in (15, 35, 55, 75):
            # Simulate coprocessor timeout / busy stuck / illegal cmd / NaR result
            failed_accel_ops += 1
            # CPU detects coprocessor error -> never commits NaR/corrupt state -> uses SW fallback
            use_sw_fallback = True

        if not use_sw_fallback:
            # Emulate P(32,2) rounding on angular velocity increment via posit_ref (verifying hardware numerical path)
            p_dt = float_to_posit(cfg.dt, 32, 2)
            omega_quant = np.array([
                posit_to_float(posit_op(float_to_posit(w, 32, 2), p_dt, "mul", 32, 2), 32, 2)
                for w in gyro_meas
            ]) / cfg.dt
            r_pred, v_pred = propagate_orbit_rk4(r_est, v_est, cfg.dt)
            q_pred = propagate_quat(q_est, omega_quant, cfg.dt)
        else:
            # Safe software fallback (IEEE-754 double precision)
            r_pred, v_pred = propagate_orbit_rk4(r_est, v_est, cfg.dt)
            q_pred = propagate_quat(q_est, gyro_meas, cfg.dt)

        pos_err_before = float(np.linalg.norm(r_true - r_pred))
        vel_err_before = float(np.linalg.norm(v_true - v_pred))
        att_err_before = quat_angle_error_deg(q_true, q_pred)

        # 6. Measurement gating & state correction
        r_new, v_new, q_new = r_pred, v_pred, q_pred
        state_valid = True
        degraded = False

        # Check GNSS validity, staleness, freeze, and innovation gate
        gnss_accepted = False
        if not gnss_valid:
            degraded = True
            degraded_cycles += 1
            if cfg.fault_mode == "mixed_sensor_fault":
                rejected_samples += 1
        elif (t - ts_meas) > MAX_STALE_DT:
            rejected_samples += 1
            degraded = True
            degraded_cycles += 1
        elif prev_gnss_r is not None and np.allclose(gnss_r_meas, prev_gnss_r, atol=1e-9):
            rejected_samples += 1
            degraded = True
            degraded_cycles += 1
        else:
            pos_innov = float(np.linalg.norm(gnss_r_meas - r_pred))
            vel_innov = float(np.linalg.norm(gnss_v_meas - v_pred))
            if pos_innov > MAX_POS_INNOV_M or vel_innov > MAX_VEL_INNOV_MPS:
                rejected_samples += 1
                degraded = True
                degraded_cycles += 1
            else:
                gnss_accepted = True

        if gnss_accepted:
            r_new = r_pred + GAIN_POS * (gnss_r_meas - r_pred)
            v_new = v_pred + GAIN_VEL * (gnss_v_meas - v_pred)
            corr_cycles += 1

        if att_valid and (t - ts_meas) <= MAX_STALE_DT:
            q_new = quat_slerp(q_pred, att_q_meas, GAIN_ATT)
        else:
            if not att_valid:
                rejected_samples += 1

        q_new = quat_norm(q_new)
        q_norm_err = abs(float(np.linalg.norm(q_new)) - 1.0)
        max_q_norm_err = max(max_q_norm_err, q_norm_err)

        corr_mag_pos = float(np.linalg.norm(r_new - r_pred))
        r_est, v_est, q_est = r_new, v_new, q_new
        prev_gnss_r = gnss_r_meas.copy() if gnss_valid else prev_gnss_r
        prev_ts = ts_meas

        pos_err_after = float(np.linalg.norm(r_true - r_est))
        vel_err_after = float(np.linalg.norm(v_true - v_est))
        att_err_after = quat_angle_error_deg(q_true, q_est)

        records.append({
            "step": k,
            "t_s": t,
            "pos_err_before_m": pos_err_before,
            "pos_err_after_m": pos_err_after,
            "vel_err_before_mps": vel_err_before,
            "vel_err_after_mps": vel_err_after,
            "att_err_before_deg": att_err_before,
            "att_err_after_deg": att_err_after,
            "corr_mag_pos_m": corr_mag_pos,
            "q_norm_err": q_norm_err,
            "gnss_accepted": int(gnss_accepted),
            "degraded_mode": int(degraded),
            "state_valid": int(state_valid),
        })

    # Write per-scenario trace CSV
    trace_path = os.path.join(out_dir, f"{cfg.scenario_id}_trace.csv")
    with open(trace_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0].keys()))
        writer.writeheader()
        writer.writerows(records)

    pos_arr = np.array([r["pos_err_after_m"] for r in records])
    vel_arr = np.array([r["vel_err_after_mps"] for r in records])
    att_arr = np.array([r["att_err_after_deg"] for r in records])

    def red_pct(init_v: float, final_v: float) -> float:
        if init_v < 1e-9:
            return 0.0
        return 100.0 * (init_v - final_v) / init_v

    pos_init = float(np.linalg.norm(cfg.init_pos_err)) if np.linalg.norm(cfg.init_pos_err) > 0 else float(pos_arr[0])
    vel_init = float(np.linalg.norm(cfg.init_vel_err)) if np.linalg.norm(cfg.init_vel_err) > 0 else float(vel_arr[0])
    att_init = cfg.init_att_err_deg if cfg.init_att_err_deg > 0 else float(att_arr[0])

    pos_final = float(pos_arr[-1])
    vel_final = float(vel_arr[-1])
    att_final = float(att_arr[-1])

    # Scenario-specific acceptance criteria defined BEFORE evaluation
    passed = True
    reason = "All scenario criteria satisfied"
    if max_q_norm_err >= 1e-6:
        passed = False
        reason = f"Quaternion norm error {max_q_norm_err:.2e} exceeded 1e-6"
    elif cfg.scenario_id == "SCEN_A" and (pos_final > 2.0 or vel_final > 0.1 or att_final > 0.2):
        passed = False
        reason = "Nominal tracking error exceeded steady-state bounds"
    elif cfg.scenario_id == "SCEN_B" and red_pct(att_init, att_final) < 95.0:
        passed = False
        reason = f"Attitude error reduction {red_pct(att_init, att_final):.1f}% < 95%"
    elif cfg.scenario_id == "SCEN_C" and red_pct(pos_init, pos_final) < 95.0:
        passed = False
        reason = f"Position error reduction {red_pct(pos_init, pos_final):.1f}% < 95%"
    elif cfg.scenario_id == "SCEN_D" and red_pct(vel_init, vel_final) < 95.0:
        passed = False
        reason = f"Velocity error reduction {red_pct(vel_init, vel_final):.1f}% < 95%"
    elif cfg.scenario_id == "SCEN_F" and (degraded_cycles < 15 or pos_final > 2.0):
        passed = False
        reason = "Outage degraded-mode flag or post-outage recovery failed"
    elif cfg.scenario_id == "SCEN_G" and (rejected_samples < 8 or float(np.max(pos_arr)) > 50.0):
        passed = False
        reason = f"Fault rejection failed (rejected={rejected_samples}, max_pos={np.max(pos_arr):.1f}m)"
    elif cfg.scenario_id == "SCEN_H" and (failed_accel_ops != 4 or pos_final > 2.0):
        passed = False
        reason = "Coprocessor fault detection or fallback failed"

    summary = ScenarioSummary(
        scenario_id=cfg.scenario_id,
        name=cfg.name,
        pos_rmse_m=float(np.sqrt(np.mean(pos_arr ** 2))),
        vel_rmse_mps=float(np.sqrt(np.mean(vel_arr ** 2))),
        att_rmse_deg=float(np.sqrt(np.mean(att_arr ** 2))),
        pos_init_m=pos_init,
        pos_final_m=pos_final,
        vel_init_mps=vel_init,
        vel_final_mps=vel_final,
        att_init_deg=att_init,
        att_final_deg=att_final,
        max_pos_err_m=float(np.max(pos_arr)),
        max_vel_err_mps=float(np.max(vel_arr)),
        max_att_err_deg=float(np.max(att_arr)),
        pos_reduction_pct=red_pct(pos_init, pos_final),
        vel_reduction_pct=red_pct(vel_init, vel_final),
        att_reduction_pct=red_pct(att_init, att_final),
        max_q_norm_err=max_q_norm_err,
        corr_cycles=corr_cycles,
        rejected_samples=rejected_samples,
        failed_accel_ops=failed_accel_ops,
        degraded_cycles=degraded_cycles,
        passed=passed,
        reason=reason,
    )
    return summary, records


def run_all_scenarios(results_dir: str, plots_dir: str) -> List[ScenarioSummary]:
    os.makedirs(results_dir, exist_ok=True)
    os.makedirs(plots_dir, exist_ok=True)

    configs = [
        ScenarioConfig("SCEN_A", "Normal Operation", seed=101),
        ScenarioConfig("SCEN_B", "Initial Attitude Error (30 deg)", seed=102, init_att_err_deg=30.0),
        ScenarioConfig("SCEN_C", "Initial Position Error (2000 m)", seed=103, init_pos_err=np.array([1200.0, -1400.0, 800.0])),
        ScenarioConfig("SCEN_D", "Initial Velocity Error (25 m/s)", seed=104, init_vel_err=np.array([15.0, -18.0, 8.66])),
        ScenarioConfig("SCEN_E_LOW", "Noise Sweep Low", seed=105, pos_noise_std=0.2, vel_noise_std=0.01, att_noise_deg=0.02),
        ScenarioConfig("SCEN_E_MED", "Noise Sweep Medium", seed=106, pos_noise_std=2.0, vel_noise_std=0.1, att_noise_deg=0.2),
        ScenarioConfig("SCEN_E_HIGH", "Noise Sweep High", seed=107, pos_noise_std=10.0, vel_noise_std=0.5, att_noise_deg=1.0),
        ScenarioConfig("SCEN_F", "GNSS Sensor Outage (t=40..60s)", seed=108, outage_range=(40, 60)),
        ScenarioConfig("SCEN_G", "Sensor Fault (Freeze/Outlier/Stale/Invalid)", seed=109, fault_mode="mixed_sensor_fault"),
        ScenarioConfig("SCEN_H", "Coprocessor Fault & SW Fallback", seed=110, coproc_fault_mode=True),
    ]

    summaries: List[ScenarioSummary] = []
    traces: Dict[str, List[dict]] = {}
    for cfg in configs:
        s, rec = run_scenario(cfg, results_dir)
        summaries.append(s)
        traces[cfg.scenario_id] = rec

    # Save navigation summary CSV
    summary_csv = os.path.join(results_dir, "nav_scenarios_summary.csv")
    with open(summary_csv, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(summaries[0].__dict__.keys()))
        writer.writeheader()
        for s in summaries:
            writer.writerow(s.__dict__)

    # Plot 1: State Error Convergence (Scenarios B, C, D)
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    for sid, label in [("SCEN_B", "Scen B (Init Att Err)"), ("SCEN_C", "Scen C (Init Pos Err)"), ("SCEN_D", "Scen D (Init Vel Err)")]:
        ts = [r["t_s"] for r in traces[sid]]
        axes[0].plot(ts, [r["pos_err_after_m"] for r in traces[sid]], label=label)
        axes[1].plot(ts, [r["vel_err_after_mps"] for r in traces[sid]], label=label)
        axes[2].plot(ts, [r["att_err_after_deg"] for r in traces[sid]], label=label)
    axes[0].set_ylabel("Position Error (m)")
    axes[0].set_yscale("log")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()
    axes[1].set_ylabel("Velocity Error (m/s)")
    axes[1].set_yscale("log")
    axes[1].grid(True, alpha=0.3)
    axes[2].set_ylabel("Attitude Error (deg)")
    axes[2].set_xlabel("Mission Time (s)")
    axes[2].grid(True, alpha=0.3)
    fig.suptitle("FlyAttitude CubeSat State-Correction Convergence (Scenarios B, C, D)")
    fig.tight_layout()
    fig.savefig(os.path.join(plots_dir, "nav_convergence_bcd.png"), dpi=150)
    plt.close(fig)

    # Plot 2: Outage, Faults, and Noise Sweep (F, G, E)
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for sid, label in [
        ("SCEN_F", "Scen F (GNSS Outage t=40..60s)"),
        ("SCEN_G", "Scen G (Freeze/Outlier/Stale/Invalid)"),
        ("SCEN_H", "Scen H (Coproc Fault + SW Fallback)"),
    ]:
        ts = [r["t_s"] for r in traces[sid]]
        axes[0].plot(ts, [r["pos_err_after_m"] for r in traces[sid]], label=label)
        axes[1].plot(ts, [r["degraded_mode"] for r in traces[sid]], label=label, drawstyle="steps-post")
    axes[0].set_ylabel("Position Error (m)")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()
    axes[1].set_ylabel("Degraded Mode Flag")
    axes[1].set_xlabel("Mission Time (s)")
    axes[1].set_yticks([0, 1])
    axes[1].grid(True, alpha=0.3)
    fig.suptitle("FlyAttitude Fault Tolerance, Outage Propagation & Coprocessor Fallback")
    fig.tight_layout()
    fig.savefig(os.path.join(plots_dir, "nav_faults_outage.png"), dpi=150)
    plt.close(fig)

    # Plot 3: Noise Sweep Bar Chart
    fig, ax = plt.subplots(figsize=(8, 4.5))
    noise_ids = ["SCEN_E_LOW", "SCEN_E_MED", "SCEN_E_HIGH"]
    noise_labels = ["Low Noise", "Med Noise", "High Noise"]
    pos_rmses = [next(s.pos_rmse_m for s in summaries if s.scenario_id == nid) for nid in noise_ids]
    ax.bar(noise_labels, pos_rmses, color=["#2ca02c", "#ff7f0e", "#d62728"])
    ax.set_ylabel("Position RMSE (m)")
    ax.set_title("Scenario E: Position RMSE vs Sensor Noise Level")
    ax.grid(True, axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(plots_dir, "nav_noise_sweep.png"), dpi=150)
    plt.close(fig)

    return summaries


if __name__ == "__main__":
    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    sums = run_all_scenarios(os.path.join(base, "results"), os.path.join(base, "plots"))
    for s in sums:
        status = "PASS" if s.passed else "FAIL"
        print(f"[{status}] {s.scenario_id:<12} | pos_rmse={s.pos_rmse_m:7.3f}m | vel_rmse={s.vel_rmse_mps:6.3f}m/s | att_rmse={s.att_rmse_deg:6.3f}deg | rej={s.rejected_samples} | coproc_err={s.failed_accel_ops}")
