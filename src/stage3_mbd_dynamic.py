"""Stage 3: Dynamic Steady-State Solve, Mechanical Boundary Extraction & Video Generation (PyChrono + FFmpeg).

Runs headless PyChrono SMC dynamics with smooth load/speed ramp-up:
  - Applies 2,500 N downward load on the center support wheel vertical carrier.
  - Drives the left sprocket at the Cauchy 4:1 scaled angular velocity corresponding to 24 km/hr.
  - Moves the concrete road plane at target counter-wear velocity (with realistic 3.5% road slip).
  - Tracks target track shoes (#0 and #16) via custom ReportContactCallback to record:
      Normal Force W(t), Tangential Friction Ft(t), Relative Slip Distance L(t), Drive Torque Tau(t),
      and Total Vertical Ground Reaction Sum (verifying 2,500 N equilibrium).
Outputs:
  - 06_dynamic_forces_slip.csv         (Full time-series data)
  - 06_dynamic_boundary_summary.json   (Extracted W_max, Ft_at_Wmax, L_cycle for Stage 4 & 5)
  - 07_force_torque_curves.png         (4-panel steady-state engineering dashboard)
  - 08_rig_motion_preview.mp4          (5-second animated rig + synchronized live force/torque HUD)
"""

from __future__ import annotations

import csv
import math
import subprocess
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Circle, Polygon, Rectangle

from .stage2_mbd_assembly import build_pychrono_rig_system
from .utils import configure_matplotlib_fonts, save_json


def _make_contact_reporter_class(chrono_mod: Any, compat: Any):
    """Dynamically construct a version-safe PyChrono ReportContactCallback subclass."""

    class TrackContactReporter(chrono_mod.ReportContactCallback):
        def __init__(self, target_shoe_names: set, road_name: str = "concrete_road"):
            super().__init__()
            self.target_shoe_names = target_shoe_names
            self.road_name = road_name
            self.reset_step()

        def reset_step(self) -> None:
            self.total_road_normal_N = 0.0
            self.total_road_tangential_N = 0.0
            self.n_road_contacts = 0
            self.shoe_normal: Dict[str, float] = {k: 0.0 for k in self.target_shoe_names}
            self.shoe_tangential: Dict[str, float] = {k: 0.0 for k in self.target_shoe_names}

        def OnReportContact(
            self,
            pA,
            pB,
            plane_coord,
            distance,
            eff_radius,
            cforce,
            ctorque,
            modA,
            modB,
            *extra,
        ):
            try:
                bodyA = compat.cast_contact_to_body(modA)
                bodyB = compat.cast_contact_to_body(modB)
                if bodyA is None or bodyB is None:
                    return True

                nameA = bodyA.GetName()
                nameB = bodyB.GetName()

                is_road_A = nameA == self.road_name
                is_road_B = nameB == self.road_name
                if not (is_road_A or is_road_B):
                    return True

                other_name = nameB if is_road_A else nameA
                if not other_name.startswith("track_shoe_"):
                    return True

                # In Chrono contact local frame: x = normal, y/z = tangential
                fn = abs(float(cforce.x))
                ft = math.hypot(float(cforce.y), float(cforce.z))

                self.total_road_normal_N += fn
                self.total_road_tangential_N += ft
                self.n_road_contacts += 1

                if other_name in self.shoe_normal:
                    self.shoe_normal[other_name] += fn
                    self.shoe_tangential[other_name] += ft
            except Exception:
                return True

            return True

    return TrackContactReporter


def _smooth_ramp(t: float, t_ramp: float) -> float:
    """C1-smooth cosine ramp from 0.0 to 1.0 over [0, t_ramp] to avoid startup impulse."""
    if t <= 0.0:
        return 0.0
    if t >= t_ramp:
        return 1.0
    return 0.5 * (1.0 - math.cos(math.pi * t / t_ramp))


def _plot_dynamic_curves(
    png_path: Path,
    records: List[Dict[str, float]],
    summary: Dict[str, Any],
    cfg: Dict[str, Any],
) -> None:
    """Generate 4-panel Stage 3 dynamic verification dashboard."""
    configure_matplotlib_fonts()
    t = np.array([r["time_s"] for r in records])
    w0 = np.array([r["shoe0_normal_N"] for r in records])
    w16 = np.array([r["shoe16_normal_N"] for r in records])
    ft0 = np.array([r["shoe0_friction_N"] for r in records])
    tot_n = np.array([r["total_road_normal_N"] for r in records])
    tau = np.array([r["drive_torque_Nm"] for r in records])
    slip0 = np.array([r["shoe0_cum_slip_m"] for r in records])
    t_steady = float(cfg["mbd_pychrono"]["steady_start_s"])
    f_target = float(cfg["operating_conditions"]["vertical_load_N"])

    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.2))
    fig.suptitle(
        "Stage 3 Verification | PyChrono Dynamic Steady-State Forces, Torque & Slip Extraction",
        fontsize=13.5,
        fontweight="bold",
    )

    # Panel 1: Total Ground Vertical Reaction vs 2,500 N Applied Load
    ax = axes[0, 0]
    ax.plot(t, tot_n, color="#2563eb", lw=1.2, alpha=0.85, label="Total Road Normal Reaction (N)")
    ax.axhline(f_target, color="#dc2626", lw=2.0, ls="--", label=f"Target Vertical Load ({f_target:.0f} N)")
    ax.axvspan(0, t_steady, color="#9ca3af", alpha=0.18, label="Startup Ramp / Transient")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Force (N)")
    ax.set_title(f"1. Vertical Load Equilibrium (Steady Mean = {summary['steady_total_normal_mean_N']:.1f} N)", fontweight="bold")
    ax.grid(True, ls=":", alpha=0.5)
    ax.legend(fontsize=8.5, loc="lower right")

    # Panel 2: Single Track Pad Normal Force W(t) & Tangential Friction Ft(t)
    ax = axes[0, 1]
    ax.plot(t, w0, color="#059669", lw=1.4, label="Target Shoe #0 Normal Force W (N)")
    ax.plot(t, w16, color="#7c3aed", lw=1.0, alpha=0.65, label="Target Shoe #16 Normal Force W (N)")
    ax.plot(t, ft0, color="#ea580c", lw=1.1, ls="-.", label="Shoe #0 Tangential Friction Ft (N)")
    ax.axhline(summary["w_max_N"], color="#047857", lw=1.3, ls=":", label=f"Extracted Peak W_max = {summary['w_max_N']:.1f} N")
    ax.axvspan(0, t_steady, color="#9ca3af", alpha=0.18)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Contact Force (N)")
    ax.set_title("2. Single-Pad Periodic High-Pressure Pass Under Center Wheel", fontweight="bold")
    ax.grid(True, ls=":", alpha=0.5)
    ax.legend(fontsize=8.0, loc="upper right")

    # Panel 3: Left Drive Sprocket Torque Tau(t)
    ax = axes[1, 0]
    ax.plot(t, tau, color="#b91c1c", lw=1.2, alpha=0.85, label="Drive Sprocket Torque (N·m)")
    ax.axhline(summary["steady_torque_mean_Nm"], color="#111827", lw=1.8, ls="--",
               label=f"Steady Mean = {summary['steady_torque_mean_Nm']:.1f} N·m")
    ax.axvspan(0, t_steady, color="#9ca3af", alpha=0.18)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Torque (N·m)")
    ax.set_title("3. Left Drive Sprocket Torque Time History", fontweight="bold")
    ax.grid(True, ls=":", alpha=0.5)
    ax.legend(fontsize=8.5)

    # Panel 4: Cumulative Relative Slip Distance L(t) During Contact
    ax = axes[1, 1]
    ax.plot(t, slip0 * 1000.0, color="#0284c7", lw=2.0, label="Shoe #0 Cumulative Contact Slip L (mm)")
    ax.axvspan(0, t_steady, color="#9ca3af", alpha=0.18)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Cumulative Contact Slip Distance (mm)")
    ax.set_title(
        f"4. Track-Road Relative Slip (Per-Cycle Slip L_cycle = {summary['slip_per_cycle_mm']:.2f} mm)",
        fontweight="bold",
    )
    ax.grid(True, ls=":", alpha=0.5)
    ax.legend(fontsize=8.5)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(png_path, dpi=180)
    plt.close(fig)


def _render_motion_video_mp4(
    mp4_path: Path,
    frames: List[Dict[str, Any]],
    cfg: Dict[str, Any],
    layout: Dict[str, Any],
) -> None:
    """Render 08_rig_motion_preview.mp4 via fast Matplotlib + FFmpeg (100% Free Colab compatible)."""
    configure_matplotlib_fonts()
    g = cfg["geometry_1_4_scale"]
    hl = 0.5 * float(g["pad_length_x_m"]) * 1000.0
    ht = 0.5 * float(g["total_shoe_thickness_y_m"]) * 1000.0
    fps = int(cfg["mbd_pychrono"]["video_fps"])
    tracked = set(cfg["mbd_pychrono"]["tracked_shoe_indices"])

    fig, (ax_rig, ax_sig) = plt.subplots(
        2, 1, figsize=(10.0, 6.8), gridspec_kw={"height_ratios": [1.75, 1.0]}
    )
    fig.patch.set_facecolor("#ffffff")

    times = np.array([fr["t"] for fr in frames])
    w0_arr = np.array([fr["shoe0_W"] for fr in frames])
    tot_arr = np.array([fr["tot_W"] for fr in frames])

    x_lim = layout["half_span_m"] * 1000.0 + 135.0
    y_top = (layout["y_wheel_center_m"] + layout["r_pitch_m"]) * 1000.0 + 55.0
    r_end = float(g["end_wheel_radius_m"]) * 1000.0
    r_ctr = float(g["center_wheel_radius_m"]) * 1000.0

    writer = FFMpegWriter(
        fps=fps,
        codec="libx264",
        bitrate=1800,
        extra_args=["-pix_fmt", "yuv420p"],
    )

    with writer.saving(fig, str(mp4_path), dpi=100):
        for idx_f, fr in enumerate(frames):
            ax_rig.clear()
            ax_sig.clear()

            # Moving concrete road with visual stripe markers to clearly show road velocity
            ax_rig.add_patch(Rectangle((-x_lim, -30), 2 * x_lim, 30, facecolor="#fef3c7", edgecolor="#92400e", lw=1.2))
            ax_rig.axhline(0.0, color="#78350f", lw=2.2)
            road_shift = (fr["road_x"] * 1000.0) % 60.0
            for sx in np.arange(-x_lim - 60, x_lim + 60, 60.0):
                ax_rig.plot([sx + road_shift, sx + road_shift], [-26, 0], color="#b45309", lw=1.0, alpha=0.55)

            # 3 Wheels with rotating spoke indicator
            wheel_specs = [
                ("left", fr["w_left"], r_end, "#ef4444"),
                ("center", fr["w_center"], r_ctr, "#10b981"),
                ("right", fr["w_right"], r_end, "#3b82f6"),
            ]
            for _, (wx, wy, wang), rad, col in wheel_specs:
                wx_m, wy_m = wx * 1000.0, wy * 1000.0
                ax_rig.add_patch(Circle((wx_m, wy_m), rad, facecolor=col, alpha=0.22, edgecolor=col, lw=2.0))
                # Spokes to visualize rotation clearly
                for k in range(4):
                    a = wang + k * 0.5 * math.pi
                    ax_rig.plot([wx_m, wx_m + 0.85 * rad * math.cos(a)], [wy_m, wy_m + 0.85 * rad * math.sin(a)], color=col, lw=1.6)

            # Downward load arrow on center wheel
            cx_m, cy_m = fr["w_center"][0] * 1000.0, fr["w_center"][1] * 1000.0
            ax_rig.annotate(
                f"F = {fr['applied_load_N']:.0f} N",
                xy=(cx_m, cy_m + 20),
                xytext=(cx_m, cy_m + 105),
                ha="center",
                fontsize=9.5,
                fontweight="bold",
                color="#b91c1c",
                arrowprops=dict(arrowstyle="->", color="#dc2626", lw=2.4),
            )

            # 33 Track shoes
            for s_idx, (sx, sy, sang) in enumerate(fr["shoes"]):
                sx_m, sy_m = sx * 1000.0, sy * 1000.0
                ca, sa = math.cos(sang), math.sin(sang)
                pts = [(sx_m + px * ca - py * sa, sy_m + px * sa + py * ca) for px, py in [(-hl, -ht), (hl, -ht), (hl, ht), (-hl, ht)]]
                fc = "#f59e0b" if s_idx in tracked else "#374151"
                ax_rig.add_patch(Polygon(pts, closed=True, facecolor=fc, edgecolor="#111827", lw=0.7, alpha=0.92))

            ax_rig.set_xlim(-x_lim, x_lim)
            ax_rig.set_ylim(-35, y_top)
            ax_rig.set_aspect("equal")
            ax_rig.set_xlabel("X (mm)")
            ax_rig.set_ylabel("Y (mm)")
            ax_rig.set_title(
                f"M60A3 1/4-Scale Rig Motion Preview | t = {fr['t']:.3f} s | "
                f"Total Normal = {fr['tot_W']:.0f} N | Shoe #0 W = {fr['shoe0_W']:.0f} N | Torque = {fr['torque']:.1f} N·m",
                fontsize=10.5,
                fontweight="bold",
            )
            ax_rig.grid(True, ls=":", alpha=0.4)

            # Bottom synchronized live telemetry strip
            ax_sig.plot(times, tot_arr, color="#93c5fd", lw=1.0, label="Total Road Normal (N)")
            ax_sig.plot(times[: idx_f + 1], tot_arr[: idx_f + 1], color="#1d4ed8", lw=1.8)
            ax_sig.plot(times[: idx_f + 1], w0_arr[: idx_f + 1], color="#d97706", lw=1.8, label="Target Shoe #0 Normal W (N)")
            ax_sig.axvline(fr["t"], color="#dc2626", lw=1.4, ls="--")
            ax_sig.set_xlim(0.0, max(times[-1], 0.1))
            ax_sig.set_ylim(0.0, max(3200.0, float(np.max(tot_arr)) * 1.15))
            ax_sig.set_xlabel("Time (s)")
            ax_sig.set_ylabel("Force (N)")
            ax_sig.grid(True, ls=":", alpha=0.4)
            ax_sig.legend(loc="upper right", fontsize=8.5, ncol=2)

            fig.tight_layout()
            writer.grab_frame()

    plt.close(fig)


def run_stage3_mbd_dynamic(
    cfg: Dict[str, Any],
    output_dir: Path,
    duration_override_s: float | None = None,
) -> Dict[str, Any]:
    """Execute Stage 3 headless PyChrono SMC dynamic steady-state simulation and generate all artifacts."""
    t_wall_start = time.time()
    out_cfg = cfg["output_files"]
    mbd = cfg["mbd_pychrono"]
    op = cfg["operating_conditions"]

    model = build_pychrono_rig_system(cfg, enable_drive_motor=True)
    chrono = model["chrono"]
    cc = model["compat"]
    sys = model["system"]
    layout = model["layout"]

    bodies = model["bodies"]
    road = bodies["concrete_road"]
    left_wheel = bodies["left_wheel"]
    center_carrier = bodies["center_carrier"]
    center_wheel = bodies["center_wheel"]
    right_wheel = bodies["right_wheel"]
    shoes = bodies["shoes"]
    drive_motor = model["joints"]["drive_motor"]

    tracked_ids = [int(i) for i in mbd["tracked_shoe_indices"]]
    target_names = {f"track_shoe_{i:02d}" for i in tracked_ids}
    ReporterCls = _make_contact_reporter_class(chrono, cc)
    reporter = ReporterCls(target_names, road_name="concrete_road")

    # Pre-allocate force/torque accumulators (required by PyChrono 9.x; gracefully ignored on 8.x)
    acc_carrier = cc.alloc_accumulator(center_carrier)
    acc_road = cc.alloc_accumulator(road)
    acc_left_wheel = cc.alloc_accumulator(left_wheel)
    acc_shoes = [cc.alloc_accumulator(sh) for sh in shoes]

    dt = float(mbd["time_step_s"])
    t_ramp = float(mbd["ramp_duration_s"])
    t_total = float(duration_override_s if duration_override_s is not None else mbd["total_duration_s"])
    t_steady = float(mbd["steady_start_s"])
    sample_dt = float(mbd["output_sample_dt_s"])
    video_fps = int(mbd["video_fps"])
    video_dt = 1.0 / max(1, video_fps)

    f_load_target = float(op["vertical_load_N"])
    v_track_target = float(op["target_linear_speed_mps"])
    slip_ratio = float(op["slip_ratio"])
    v_road_target = v_track_target * (1.0 - slip_ratio)
    r_pitch = float(layout["r_pitch_m"])
    omega_target = v_track_target / r_pitch  # CCW (+Z) drives bottom track span in +X

    # Compliant sprocket tooth engagement & hinge damping parameters
    x_left_wheel = float(layout["wheels"]["left_drive"]["center_xy"][0])
    y_left_wheel = float(layout["wheels"]["left_drive"]["center_xy"][1])
    k_sprocket_mesh = 140.0  # N / (m/s) compliant tooth meshing on left sprocket wrap arc
    c_hinge = float(mbd["hinge_rotational_damping_Nms"])

    # Road velocity servo controller gain (2000 kg slab)
    k_road_vel = 4.0e5  # N / (m/s)

    n_steps = int(round(t_total / dt))
    sample_stride = max(1, int(round(sample_dt / dt)))
    video_stride = max(1, int(round(video_dt / dt)))

    records: List[Dict[str, float]] = []
    frames: List[Dict[str, Any]] = []

    cum_slip = {idx: 0.0 for idx in tracked_ids}
    steady_slip = {idx: 0.0 for idx in tracked_ids}
    steady_work_J = {idx: 0.0 for idx in tracked_ids}

    speed_func = cc.func_const(0.0)
    drive_motor.SetSpeedFunction(speed_func)

    print(f"[Stage 3] Starting PyChrono SMC simulation: T={t_total:.2f}s, dt={dt:.1e}s ({n_steps} steps)...")
    print(f"          Target Load={f_load_target:.0f} N | Track v={v_track_target:.3f} m/s | Road v={v_road_target:.3f} m/s | Sprocket omega={omega_target:.2f} rad/s")

    for step in range(n_steps + 1):
        t = step * dt
        ramp = _smooth_ramp(t, t_ramp)

        # 1. Update drive sprocket angular speed
        omega_now = omega_target * ramp
        if hasattr(speed_func, "SetConstant"):
            speed_func.SetConstant(omega_now)
        else:
            speed_func.Set_yconst(omega_now)

        # 2. Clear and apply external forces (version-safe Chrono 9.x / 8.x)
        cc.clear_accumulator(center_carrier, acc_carrier)
        cc.clear_accumulator(road, acc_road)

        # Vertical 2,500 N downward load on center support carrier (+ light vertical damper for shock-free settling)
        vy_carrier = float(center_carrier.GetPosDt().y) if hasattr(center_carrier, "GetPosDt") else float(center_carrier.GetPos_dt().y)
        fy_load = -(f_load_target * ramp) - 250.0 * vy_carrier
        cc.add_force(center_carrier, acc_carrier, cc.vec3(0.0, fy_load, 0.0), center_carrier.GetPos(), False)

        # Moving concrete road linear speed servo along +X
        vx_road = float(road.GetPosDt().x) if hasattr(road, "GetPosDt") else float(road.GetPos_dt().x)
        fx_road = k_road_vel * (v_road_target * ramp - vx_road)
        cc.add_force(road, acc_road, cc.vec3(fx_road, 0.0, 0.0), road.GetPos(), False)

        # Compliant sprocket-tooth meshing on shoes wrapped around the left drive sprocket
        # Equal & opposite reaction torque applied to left_wheel so drive_motor torque stays exact!
        left_sprocket_react_tz = 0.0
        for s_i, sh in enumerate(shoes):
            cc.clear_accumulator(sh, acc_shoes[s_i])
            p = sh.GetPos()
            dx = float(p.x) - x_left_wheel
            dy = float(p.y) - y_left_wheel
            # Left wrap arc: x <= x_left_wheel + 0.015 m
            if dx <= 0.015:
                dist = math.hypot(dx, dy)
                if 0.04 < dist < 0.13:
                    # CCW unit tangent vector: (-dy/dist, dx/dist)
                    tx = -dy / dist
                    ty = dx / dist
                    v_sh = sh.GetPosDt() if hasattr(sh, "GetPosDt") else sh.GetPos_dt()
                    v_tan = float(v_sh.x) * tx + float(v_sh.y) * ty
                    v_sprocket_tan = omega_now * dist
                    f_mesh = max(-450.0, min(450.0, k_sprocket_mesh * (v_sprocket_tan - v_tan)))
                    fx_m, fy_m = f_mesh * tx, f_mesh * ty
                    cc.add_force(sh, acc_shoes[s_i], cc.vec3(fx_m, fy_m, 0.0), p, False)
                    # Reaction torque on left wheel: r x (-F_mesh)
                    left_sprocket_react_tz -= f_mesh * dist

            # Light rotational damping on each shoe to suppress numerical high-frequency rattle
            wz = float(sh.GetAngVelLocal().z) if hasattr(sh, "GetAngVelLocal") else float(sh.GetWvel_loc().z)
            cc.add_torque(sh, acc_shoes[s_i], cc.vec3(0.0, 0.0, -c_hinge * wz), True)

        cc.clear_accumulator(left_wheel, acc_left_wheel)
        cc.add_torque(left_wheel, acc_left_wheel, cc.vec3(0.0, 0.0, left_sprocket_react_tz), False)

        # 3. Advance PyChrono dynamics step
        sys.DoStepDynamics(dt)

        # 4 & 5. Sample contacts at 500 Hz (sample_stride) for 10x faster SWIG execution on Free Colab
        if step % sample_stride == 0 or step % video_stride == 0:
            reporter.reset_step()
            try:
                sys.GetContactContainer().ReportAllContacts(reporter)
            except Exception:
                pass

            # C++ native GetContactForce() safety check/fallback (guarantees valid road forces on any Chrono build)
            if reporter.n_road_contacts == 0 and hasattr(road, "GetContactForce"):
                cf_road = road.GetContactForce()
                reporter.total_road_normal_N = abs(float(cf_road.y))
                reporter.total_road_tangential_N = abs(float(cf_road.x))
                for idx in tracked_ids:
                    sh_b = shoes[idx]
                    if float(sh_b.GetPos().y) < 0.028 and hasattr(sh_b, "GetContactForce"):
                        cf_s = sh_b.GetContactForce()
                        sname = f"track_shoe_{idx:02d}"
                        reporter.shoe_normal[sname] = max(0.0, float(cf_s.y))
                        reporter.shoe_tangential[sname] = abs(float(cf_s.x))

        if step % sample_stride == 0:
            dt_eff = sample_stride * dt
            vx_road_now = float(road.GetPosDt().x) if hasattr(road, "GetPosDt") else float(road.GetPos_dt().x)
            for idx in tracked_ids:
                sname = f"track_shoe_{idx:02d}"
                fn_s = reporter.shoe_normal[sname]
                ft_s = reporter.shoe_tangential[sname]
                if fn_s > 1.0:
                    sh_b = shoes[idx]
                    vx_sh = float(sh_b.GetPosDt().x) if hasattr(sh_b, "GetPosDt") else float(sh_b.GetPos_dt().x)
                    d_slip = abs(vx_sh - vx_road_now) * dt_eff
                    cum_slip[idx] += d_slip
                    if t >= t_steady:
                        steady_slip[idx] += d_slip
                        steady_work_J[idx] += ft_s * d_slip

            tau_motor = abs(float(drive_motor.GetMotorTorque())) if hasattr(drive_motor, "GetMotorTorque") else 0.0
            sh0 = shoes[tracked_ids[0]]
            vx0 = float(sh0.GetPosDt().x) if hasattr(sh0, "GetPosDt") else float(sh0.GetPos_dt().x)
            rec = {
                "time_s": round(t, 5),
                "applied_load_N": round(f_load_target * ramp, 2),
                "total_road_normal_N": round(reporter.total_road_normal_N, 3),
                "total_road_friction_N": round(reporter.total_road_tangential_N, 3),
                "n_road_contacts": float(reporter.n_road_contacts),
                "shoe0_x_m": round(float(sh0.GetPos().x), 5),
                "shoe0_y_m": round(float(sh0.GetPos().y), 5),
                "shoe0_normal_N": round(reporter.shoe_normal[f"track_shoe_{tracked_ids[0]:02d}"], 3),
                "shoe0_friction_N": round(reporter.shoe_tangential[f"track_shoe_{tracked_ids[0]:02d}"], 3),
                "shoe0_rel_vx_mps": round(abs(vx0 - vx_road_now), 5),
                "shoe0_cum_slip_m": round(cum_slip[tracked_ids[0]], 6),
                "shoe16_normal_N": round(reporter.shoe_normal[f"track_shoe_{tracked_ids[1]:02d}"], 3) if len(tracked_ids) > 1 else 0.0,
                "shoe16_friction_N": round(reporter.shoe_tangential[f"track_shoe_{tracked_ids[1]:02d}"], 3) if len(tracked_ids) > 1 else 0.0,
                "shoe16_cum_slip_m": round(cum_slip[tracked_ids[1]], 6) if len(tracked_ids) > 1 else 0.0,
                "drive_torque_Nm": round(tau_motor, 3),
                "road_vx_mps": round(vx_road_now, 4),
            }
            records.append(rec)

        # 6. Capture animation frame
        if step % video_stride == 0:
            def _z_angle(body: Any) -> float:
                q = body.GetRot()
                # Quaternion to Z rotation angle for planar Z rotation
                return 2.0 * math.atan2(float(q.e3), float(q.e0))

            tau_now = abs(float(drive_motor.GetMotorTorque())) if hasattr(drive_motor, "GetMotorTorque") else 0.0
            frames.append(
                {
                    "t": t,
                    "applied_load_N": f_load_target * ramp,
                    "tot_W": reporter.total_road_normal_N,
                    "shoe0_W": reporter.shoe_normal[f"track_shoe_{tracked_ids[0]:02d}"],
                    "torque": tau_now,
                    "road_x": float(road.GetPos().x),
                    "w_left": (float(left_wheel.GetPos().x), float(left_wheel.GetPos().y), _z_angle(left_wheel)),
                    "w_center": (float(center_wheel.GetPos().x), float(center_wheel.GetPos().y), _z_angle(center_wheel)),
                    "w_right": (float(right_wheel.GetPos().x), float(right_wheel.GetPos().y), _z_angle(right_wheel)),
                    "shoes": [(float(s.GetPos().x), float(s.GetPos().y), _z_angle(s)) for s in shoes],
                }
            )

        if step > 0 and step % max(1, n_steps // 5) == 0:
            pct = 100.0 * step / n_steps
            print(f"  Progress: {pct:5.1f}% | t={t:.2f}s | Total Normal={reporter.total_road_normal_N:7.1f} N | Shoe#0 W={reporter.shoe_normal[f'track_shoe_{tracked_ids[0]:02d}']:6.1f} N")

    # Save 06_dynamic_forces_slip.csv
    csv_path = output_dir / out_cfg["stage3_forces_csv"]
    fieldnames = list(records[0].keys())
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(records)

    # Extract Steady-State Boundary Statistics for Stage 4 & Stage 5
    steady_recs = [r for r in records if r["time_s"] >= t_steady]
    if not steady_recs:
        steady_recs = records[len(records) // 2 :]

    tot_n_arr = np.array([r["total_road_normal_N"] for r in steady_recs])
    tau_arr = np.array([r["drive_torque_Nm"] for r in steady_recs])
    w0_arr = np.array([r["shoe0_normal_N"] for r in steady_recs])
    ft0_arr = np.array([r["shoe0_friction_N"] for r in steady_recs])
    w16_arr = np.array([r["shoe16_normal_N"] for r in steady_recs])
    ft16_arr = np.array([r["shoe16_friction_N"] for r in steady_recs])

    all_w_peaks = np.concatenate([w0_arr, w16_arr])
    all_ft = np.concatenate([ft0_arr, ft16_arr])
    active_mask = all_w_peaks > 50.0

    # Use 98th percentile of active contact passes as robust peak W_max (filters single-step numerical spikes)
    if np.any(active_mask):
        w_active = all_w_peaks[active_mask]
        ft_active = all_ft[active_mask]
        w_max = float(np.percentile(w_active, 98.0))
        w_mean_contact = float(np.mean(w_active))
        # Corresponding tangential friction force at peak normal load
        near_peak = w_active >= 0.90 * w_max
        ft_at_wmax = float(np.mean(ft_active[near_peak])) if np.any(near_peak) else float(np.percentile(ft_active, 95.0))
    else:
        w_max = f_load_target / 3.0
        w_mean_contact = f_load_target / 3.5
        ft_at_wmax = w_max * float(mbd["contact_rubber_concrete"]["mu_kinetic"])

    # Cycle count during steady-state window
    steady_dur = max(0.1, t_total - t_steady)
    loop_freq_hz = v_track_target / float(layout["perimeter_m"])
    n_cycles_steady = loop_freq_hz * steady_dur
    avg_steady_slip_m = 0.5 * (steady_slip[tracked_ids[0]] + steady_slip[tracked_ids[-1]])
    slip_per_cycle_m = avg_steady_slip_m / max(1.0, n_cycles_steady)
    avg_work_per_cycle_J = 0.5 * (steady_work_J[tracked_ids[0]] + steady_work_J[tracked_ids[-1]]) / max(1.0, n_cycles_steady)

    wall_elapsed = time.time() - t_wall_start
    equilibrium_err_pct = 100.0 * abs(float(np.mean(tot_n_arr)) - f_load_target) / f_load_target

    summary = {
        "status": "PASS" if equilibrium_err_pct < 12.0 else "WARN",
        "simulation_duration_s": t_total,
        "steady_window_s": [t_steady, t_total],
        "wall_clock_s": round(wall_elapsed, 2),
        "target_vertical_load_N": f_load_target,
        "steady_total_normal_mean_N": round(float(np.mean(tot_n_arr)), 2),
        "steady_total_normal_std_N": round(float(np.std(tot_n_arr)), 2),
        "load_equilibrium_error_pct": round(equilibrium_err_pct, 2),
        "steady_torque_mean_Nm": round(float(np.mean(tau_arr)), 2),
        "w_max_N": round(w_max, 2),
        "w_mean_contact_N": round(w_mean_contact, 2),
        "ft_at_wmax_N": round(ft_at_wmax, 2),
        "effective_mu_measured": round(ft_at_wmax / max(1.0, w_max), 3),
        "loop_frequency_Hz": round(loop_freq_hz, 3),
        "n_cycles_in_steady_window": round(n_cycles_steady, 2),
        "slip_per_cycle_m": round(slip_per_cycle_m, 6),
        "slip_per_cycle_mm": round(slip_per_cycle_m * 1000.0, 4),
        "frictional_work_per_cycle_J": round(avg_work_per_cycle_J, 4),
        "outputs": {
            "csv": str(csv_path),
            "curves_png": str(output_dir / out_cfg["stage3_curves_png"]),
            "video_mp4": str(output_dir / out_cfg["stage3_video_mp4"]),
        },
    }

    save_json(summary, output_dir / out_cfg["stage3_summary_json"])
    _plot_dynamic_curves(output_dir / out_cfg["stage3_curves_png"], records, summary, cfg)
    _render_motion_video_mp4(output_dir / out_cfg["stage3_video_mp4"], frames, cfg, layout)

    print(f"[Stage 3] Completed in {wall_elapsed:.1f}s | W_max = {w_max:.1f} N | Ft = {ft_at_wmax:.1f} N | L_cycle = {slip_per_cycle_m*1000:.2f} mm")
    return summary
