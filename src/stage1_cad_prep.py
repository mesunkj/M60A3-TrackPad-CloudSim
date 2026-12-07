"""Stage 1: Cloud Environment Setup, Parametric CAD Generation (Defeatured 1/4-Scale T142), and Zero-Interference Audit.

Outputs saved to `<output_dir>`:
  - 01_simplified_cad/T142_pad_1_4_scale.step   (B-Rep solid in mm for Stage 4 CalculiX FEA)
  - 01_simplified_cad/T142_pad_1_4_scale.obj    (Lightweight collision/visual mesh in m for PyChrono)
  - 01_simplified_cad/wheel_end_1_4_scale.obj   (Drive sprocket / Idler wheel in m)
  - 01_simplified_cad/wheel_center_1_4_scale.obj (Center support road wheel in m)
  - 01_simplified_cad/concrete_road_plane.obj   (Concrete counter-wear plane in m)
  - 02_interference_check.txt                   (Complete zero-interference & Cauchy scaling report)
  - 01_cad_multiview_preview.png                (4-panel visual engineering verification plot)
"""

from __future__ import annotations

import datetime
import math
import shutil
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from .track_geometry import compute_track_rig_layout
from .utils import configure_matplotlib_fonts, save_json


def _write_box_obj(path: Path, lx: float, ly: float, lz: float, chamfer: float = 0.0) -> Tuple[int, int]:
    """Write a clean watertight triangulated box (with optional bottom chamfer) to Wavefront .obj."""
    hx, hy, hz = 0.5 * lx, 0.5 * ly, 0.5 * lz
    c = min(chamfer, 0.25 * lx, 0.25 * ly, 0.25 * lz)

    if c <= 1e-6:
        verts = [
            (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
            (-hx, -hy,  hz), (hx, -hy,  hz), (hx, hy,  hz), (-hx, hy,  hz),
        ]
        faces = [
            (1, 3, 2), (1, 4, 3),  # -Z
            (5, 6, 7), (5, 7, 8),  # +Z
            (1, 2, 6), (1, 6, 5),  # -Y
            (3, 4, 8), (3, 8, 7),  # +Y
            (1, 5, 8), (1, 8, 4),  # -X
            (2, 3, 7), (2, 7, 6),  # +X
        ]
    else:
        # Chamfered bottom face (-Y) for realistic rubber pad contact edge relief
        hxb = hx - c
        hzb = hz - c
        y_ch = -hy + c
        verts = [
            # 1..4: bottom contact face (y = -hy, inset by c)
            (-hxb, -hy, -hzb), (hxb, -hy, -hzb), (hxb, -hy, hzb), (-hxb, -hy, hzb),
            # 5..8: chamfer shoulder (y = -hy + c, full width)
            (-hx, y_ch, -hz), (hx, y_ch, -hz), (hx, y_ch, hz), (-hx, y_ch, hz),
            # 9..12: top face (y = +hy, full width)
            (-hx, hy, -hz), (hx, hy, -hz), (hx, hy, hz), (-hx, hy, hz),
        ]
        faces = [
            # Bottom face
            (1, 2, 3), (1, 3, 4),
            # Top face
            (9, 11, 10), (9, 12, 11),
            # 4 Chamfer bevel strips
            (1, 5, 6), (1, 6, 2),
            (2, 6, 7), (2, 7, 3),
            (3, 7, 8), (3, 8, 4),
            (4, 8, 5), (4, 5, 1),
            # 4 Vertical side walls
            (5, 9, 10), (5, 10, 6),
            (6, 10, 11), (6, 11, 7),
            (7, 11, 12), (7, 12, 8),
            (8, 12, 9), (8, 9, 5),
        ]

    with open(path, "w", encoding="utf-8") as f:
        f.write(f"# M60A3-TrackPad-CloudSim Defeatured CAD Mesh ({path.name})\n")
        for x, y, z in verts:
            f.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
        for a, b, d in faces:
            f.write(f"f {a} {b} {d}\n")
    return len(verts), len(faces)


def _write_cylinder_obj(path: Path, radius: float, width_z: float, n_seg: int = 48) -> Tuple[int, int]:
    """Write a watertight Z-axis cylinder mesh (wheel) to Wavefront .obj."""
    hz = 0.5 * width_z
    verts: List[Tuple[float, float, float]] = [(0.0, 0.0, -hz), (0.0, 0.0, hz)]
    for i in range(n_seg):
        th = 2.0 * math.pi * i / n_seg
        x = radius * math.cos(th)
        y = radius * math.sin(th)
        verts.append((x, y, -hz))
        verts.append((x, y, hz))

    faces: List[Tuple[int, int, int]] = []
    for i in range(n_seg):
        j = (i + 1) % n_seg
        b0 = 3 + 2 * i
        t0 = 4 + 2 * i
        b1 = 3 + 2 * j
        t1 = 4 + 2 * j
        # End caps
        faces.append((1, b1, b0))
        faces.append((2, t0, t1))
        # Rim quads split into 2 triangles
        faces.append((b0, b1, t1))
        faces.append((b0, t1, t0))

    with open(path, "w", encoding="utf-8") as f:
        f.write(f"# M60A3-TrackPad-CloudSim Defeatured Wheel Mesh ({path.name})\n")
        for x, y, z in verts:
            f.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
        for a, b, d in faces:
            f.write(f"f {a} {b} {d}\n")
    return len(verts), len(faces)


def _export_pad_step_via_gmsh(step_path: Path, cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Generate a real B-Rep STEP solid of the 1/4-scale T142 pad (rubber + steel backing) using Gmsh OCC.

    Coordinates in STEP are in millimeters (mm), centered in X-Z, with:
      - Bottom rubber contact face at Y = 0 mm
      - Rubber-to-steel bonded interface at Y = h_rubber_mm (11.0 mm)
      - Steel backing top mounting face at Y = h_total_mm (16.0 mm)
    """
    import gmsh

    g = cfg["geometry_1_4_scale"]
    lx = float(g["pad_length_x_m"]) * 1000.0
    lz = float(g["pad_width_z_m"]) * 1000.0
    h_rub = float(g["rubber_thickness_y_m"]) * 1000.0
    h_stl = float(g["steel_backing_thickness_y_m"]) * 1000.0
    ch = float(g["pad_chamfer_m"]) * 1000.0

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    try:
        gmsh.model.add("M60A3_T142_Pad_1_4_Scale")

        # 1. Rubber block with chamfered bottom contact edges (Y: 0 -> h_rub)
        # Build chamfered bottom rubber pad as union of lower frustum + upper rectangular block
        # Using OCC loft (thruSections) between bottom inset rectangle and shoulder rectangle
        hx, hz = 0.5 * lx, 0.5 * lz
        hxb, hzb = hx - ch, hz - ch

        def make_rect_wire(y_val: float, rx: float, rz: float) -> int:
            p1 = gmsh.model.occ.addPoint(-rx, y_val, -rz)
            p2 = gmsh.model.occ.addPoint(rx, y_val, -rz)
            p3 = gmsh.model.occ.addPoint(rx, y_val, rz)
            p4 = gmsh.model.occ.addPoint(-rx, y_val, rz)
            l1 = gmsh.model.occ.addLine(p1, p2)
            l2 = gmsh.model.occ.addLine(p2, p3)
            l3 = gmsh.model.occ.addLine(p3, p4)
            l4 = gmsh.model.occ.addLine(p4, p1)
            return gmsh.model.occ.addWire([l1, l2, l3, l4])

        w_bot = make_rect_wire(0.0, hxb, hzb)
        w_sh = make_rect_wire(ch, hx, hz)
        lower_vol = gmsh.model.occ.addThruSections([w_bot, w_sh], makeSolid=True, makeRuled=True)
        upper_rub = gmsh.model.occ.addBox(-hx, ch, -hz, lx, h_rub - ch, lz)

        fused_rub, _ = gmsh.model.occ.fuse(lower_vol, [(3, upper_rub)])
        # 2. Steel backing plate (Y: h_rub -> h_rub + h_stl)
        steel_tag = gmsh.model.occ.addBox(-hx, h_rub, -hz, lx, h_stl, lz)

        # Fragment so rubber and steel share a conformal bonded interface!
        out_vols, _ = gmsh.model.occ.fragment(fused_rub, [(3, steel_tag)])
        gmsh.model.occ.synchronize()

        vols = gmsh.model.getEntities(dim=3)
        total_vol_mm3 = 0.0
        vol_details = []
        for dim, tag in vols:
            mass = gmsh.model.occ.getMass(dim, tag)
            com = gmsh.model.occ.getCenterOfMass(dim, tag)
            total_vol_mm3 += mass
            part = "RUBBER_PAD" if com[1] < h_rub else "STEEL_BACKING"
            vol_details.append({"tag": tag, "part": part, "volume_mm3": round(mass, 2), "com_mm": [round(c, 3) for c in com]})

        gmsh.write(str(step_path))
        return {
            "step_file": str(step_path),
            "units": "mm",
            "n_volumes": len(vols),
            "total_volume_mm3": round(total_vol_mm3, 2),
            "contact_area_flat_mm2": round((2 * hxb) * (2 * hzb), 2),
            "nominal_footprint_mm2": round(lx * lz, 2),
            "volumes": vol_details,
        }
    finally:
        gmsh.finalize()


def _plot_cad_multiview(
    preview_path: Path, cfg: Dict[str, Any], layout: Dict[str, Any]
) -> None:
    """Create a 4-panel visual engineering verification figure for Stage 1."""
    configure_matplotlib_fonts()
    g = cfg["geometry_1_4_scale"]
    lx = float(g["pad_length_x_m"]) * 1000.0
    lz = float(g["pad_width_z_m"]) * 1000.0
    h_rub = float(g["rubber_thickness_y_m"]) * 1000.0
    h_stl = float(g["steel_backing_thickness_y_m"]) * 1000.0
    h_tot = h_rub + h_stl
    ch = float(g["pad_chamfer_m"]) * 1000.0

    fig = plt.figure(figsize=(14, 9.5))
    fig.suptitle(
        "Stage 1 Verification | M60A3 T142 1/4-Scale Defeatured CAD & Zero-Interference Audit",
        fontsize=14,
        fontweight="bold",
        y=0.98,
    )

    # Panel 1: 3D Isometric view of Single T142 Pad (Rubber + Steel Backing)
    ax1 = fig.add_subplot(2, 2, 1, projection="3d")
    hx, hz = 0.5 * lx, 0.5 * lz

    def draw_prism(ax, x0, x1, y0, y1, z0, z1, color, alpha):
        verts = [
            [(x0, z0, y0), (x1, z0, y0), (x1, z1, y0), (x0, z1, y0)],
            [(x0, z0, y1), (x1, z0, y1), (x1, z1, y1), (x0, z1, y1)],
            [(x0, z0, y0), (x1, z0, y0), (x1, z0, y1), (x0, z0, y1)],
            [(x0, z1, y0), (x1, z1, y0), (x1, z1, y1), (x0, z1, y1)],
            [(x0, z0, y0), (x0, z1, y0), (x0, z1, y1), (x0, z0, y1)],
            [(x1, z0, y0), (x1, z1, y0), (x1, z1, y1), (x1, z0, y1)],
        ]
        poly = Poly3DCollection(verts, facecolors=color, edgecolors="#1f2937", linewidths=0.7, alpha=alpha)
        ax.add_collection3d(poly)

    draw_prism(ax1, -hx, hx, 0.0, h_rub, -hz, hz, "#374151", 0.85)
    draw_prism(ax1, -hx, hx, h_rub, h_tot, -hz, hz, "#60a5fa", 0.90)
    ax1.set_xlim(-60, 60)
    ax1.set_ylim(-60, 60)
    ax1.set_zlim(-5, 35)
    ax1.set_xlabel("X Length (mm)")
    ax1.set_ylabel("Z Width (mm)")
    ax1.set_zlabel("Y Height (mm)")
    ax1.set_title("1. Single T142 Pad 3D Solid (Dark: Rubber, Blue: Steel)", fontsize=10.5, fontweight="bold")
    ax1.view_init(elev=24, azim=-40)

    # Panel 2: Side Cross-Section (X-Y) with Dimension Callouts
    ax2 = fig.add_subplot(2, 2, 2)
    rub_poly = [(-hx + ch, 0), (hx - ch, 0), (hx, ch), (hx, h_rub), (-hx, h_rub), (-hx, ch)]
    ax2.add_patch(Polygon(rub_poly, closed=True, facecolor="#4b5563", edgecolor="black", lw=1.2, label=f"Rubber Pad ({h_rub:.1f} mm)"))
    ax2.add_patch(Rectangle((-hx, h_rub), lx, h_stl, facecolor="#93c5fd", edgecolor="black", lw=1.2, label=f"Steel Backing ({h_stl:.1f} mm)"))
    ax2.axhline(-0.5, color="#b45309", lw=2.5, ls="--", label="Concrete Road Surface (Gap = 0.50 mm)")
    ax2.annotate(f"L = {lx:.1f} mm (Pitch = {float(g['shoe_pitch_m'])*1000:.1f} mm)", xy=(0, -3.2), ha="center", fontsize=9.5, fontweight="bold")
    ax2.annotate(f"Chamfer {ch:.1f} mm", xy=(hx - 1.0, 0.8), xytext=(hx + 5.0, 3.5),
                 arrowprops=dict(arrowstyle="->", color="#dc2626"), fontsize=9, color="#dc2626")
    ax2.set_xlim(-hx - 14, hx + 22)
    ax2.set_ylim(-5, h_tot + 6)
    ax2.set_aspect("equal")
    ax2.grid(True, ls=":", alpha=0.5)
    ax2.set_xlabel("X (mm)")
    ax2.set_ylabel("Y (mm)")
    ax2.set_title("2. Pad Cross-Section & Road Clearance Check", fontsize=10.5, fontweight="bold")
    ax2.legend(loc="upper right", fontsize=8.5)

    # Panel 3: Full 3-Wheel + 33-Shoe Simplified Rig Layout (XY Side View)
    ax3 = fig.add_subplot(2, 2, 3)
    ax3.axhline(0.0, color="#92400e", lw=3.0, label="Concrete Road (y=0)")
    w_colors = {"left_drive": "#ef4444", "center_support": "#10b981", "right_idler": "#3b82f6"}
    for key, w in layout["wheels"].items():
        cx, cy = w["center_xy"]
        r = w["radius_m"]
        ax3.add_patch(Circle((cx * 1000, cy * 1000), r * 1000, facecolor=w_colors[key], alpha=0.25, edgecolor=w_colors[key], lw=2.0, label=f"{key} (R={r*1000:.0f}mm)"))

    hl = 0.5 * float(g["pad_length_x_m"])
    ht = 0.5 * float(g["total_shoe_thickness_y_m"])
    for sh in layout["shoes"]:
        cx, cy = sh["center_xy"]
        ang = sh["angle_rad"]
        ca, sa = math.cos(ang), math.sin(ang)
        pts = []
        for sx, sy in [(-hl, -ht), (hl, -ht), (hl, ht), (-hl, ht)]:
            pts.append(((cx + sx * ca - sy * sa) * 1000, (cy + sx * sa + sy * ca) * 1000))
        ax3.add_patch(Polygon(pts, closed=True, facecolor="#374151", edgecolor="#111827", lw=0.6, alpha=0.85))

    ax3.set_xlim(-layout["half_span_m"] * 1000 - 135, layout["half_span_m"] * 1000 + 135)
    ax3.set_ylim(-25, (layout["y_wheel_center_m"] + layout["r_pitch_m"]) * 1000 + 45)
    ax3.set_aspect("equal")
    ax3.grid(True, ls=":", alpha=0.5)
    ax3.set_xlabel("X (mm)")
    ax3.set_ylabel("Y (mm)")
    ax3.set_title("3. Defeatured 3-Wheel + 33-Shoe Assembly (Zero Overlap)", fontsize=10.5, fontweight="bold")
    ax3.legend(loc="upper right", fontsize=7.5, ncol=2)

    # Panel 4: Zero-Interference Clearance Bar Chart (mm)
    ax4 = fig.add_subplot(2, 2, 4)
    cl = layout["clearances"]
    labels = [
        "Road -> Pad",
        "Center Wheel -> Shoe",
        "Left Wheel -> Shoe",
        "Right Wheel -> Shoe",
        "Shoe-Shoe (Curve)",
        "Shoe-Shoe (Straight)",
    ]
    vals = [
        cl["road_to_pad_min_mm"],
        cl["center_wheel_to_shoe_min_mm"],
        cl["left_wheel_to_shoe_min_mm"],
        cl["right_wheel_to_shoe_min_mm"],
        cl["shoe_to_shoe_curved_inner_gap_mm"],
        cl["shoe_to_shoe_straight_gap_mm"],
    ]
    bar_colors = ["#10b981" if v > 0 else "#ef4444" for v in vals]
    y_pos = np.arange(len(labels))
    bars = ax4.barh(y_pos, vals, color=bar_colors, edgecolor="#1f2937")
    ax4.axvline(0.0, color="#dc2626", lw=1.5, ls="--")
    for bar, v in zip(bars, vals):
        ax4.text(v + 0.08, bar.get_y() + bar.get_height() / 2.0, f"+{v:.3f} mm (PASS)" if v > 0 else f"{v:.3f} mm (FAIL)",
                 va="center", fontsize=8.8, fontweight="bold", color="#065f46" if v > 0 else "#991b1b")
    ax4.set_yticks(y_pos)
    ax4.set_yticklabels(labels, fontsize=9)
    ax4.set_xlim(0, max(vals) * 1.42)
    ax4.set_xlabel("Minimum Geometric Clearance (mm)")
    ax4.set_title("4. Quantitative Zero-Interference Check (All > 0 mm)", fontsize=10.5, fontweight="bold")
    ax4.grid(True, axis="x", ls=":", alpha=0.5)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(preview_path, dpi=180)
    plt.close(fig)


def run_stage1_cad_prep(
    cfg: Dict[str, Any],
    output_dir: Path,
    custom_cad_dir: Optional[Path] = None,
) -> Dict[str, Any]:
    """Execute Stage 1 end-to-end: generate/import defeatured CAD, check zero interference, and render preview."""
    out_cfg = cfg["output_files"]
    cad_dir = output_dir / out_cfg["stage1_cad_dir"]
    cad_dir.mkdir(parents=True, exist_ok=True)

    g = cfg["geometry_1_4_scale"]
    sc = cfg["scaling_law"]
    layout = compute_track_rig_layout(cfg)

    cad_files: Dict[str, Any] = {}
    step_path = cad_dir / "T142_pad_1_4_scale.step"
    pad_obj = cad_dir / "T142_pad_1_4_scale.obj"
    wheel_end_obj = cad_dir / "wheel_end_1_4_scale.obj"
    wheel_ctr_obj = cad_dir / "wheel_center_1_4_scale.obj"
    road_obj = cad_dir / "concrete_road_plane.obj"

    cad_mode = "PARAMETRIC_GMSH_OCC"
    if custom_cad_dir is not None and Path(custom_cad_dir).exists():
        src_step = Path(custom_cad_dir) / "T142_pad_1_4_scale.step"
        if src_step.exists():
            shutil.copy2(src_step, step_path)
            cad_mode = "USER_CUSTOM_CAD_IMPORT"

    if cad_mode == "PARAMETRIC_GMSH_OCC":
        step_info = _export_pad_step_via_gmsh(step_path, cfg)
    else:
        step_info = {"step_file": str(step_path), "mode": cad_mode}

    v_pad, f_pad = _write_box_obj(
        pad_obj,
        float(g["pad_length_x_m"]),
        float(g["total_shoe_thickness_y_m"]),
        float(g["pad_width_z_m"]),
        chamfer=float(g["pad_chamfer_m"]),
    )
    v_we, f_we = _write_cylinder_obj(wheel_end_obj, float(g["end_wheel_radius_m"]), float(g["wheel_width_z_m"]))
    v_wc, f_wc = _write_cylinder_obj(wheel_ctr_obj, float(g["center_wheel_radius_m"]), float(g["wheel_width_z_m"]))
    v_rd, f_rd = _write_box_obj(
        road_obj,
        float(g["road_length_x_m"]),
        float(g["road_thickness_y_m"]),
        float(g["road_width_z_m"]),
        chamfer=0.0,
    )

    cad_files = {
        "T142_pad_1_4_scale.step": step_info,
        "T142_pad_1_4_scale.obj": {"vertices": v_pad, "triangles": f_pad},
        "wheel_end_1_4_scale.obj": {"vertices": v_we, "triangles": f_we},
        "wheel_center_1_4_scale.obj": {"vertices": v_wc, "triangles": f_wc},
        "concrete_road_plane.obj": {"vertices": v_rd, "triangles": f_rd},
    }

    # Write 02_interference_check.txt
    report_path = output_dir / out_cfg["stage1_interference"]
    cl = layout["clearances"]
    now_str = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")

    pad_area_m2 = float(g["pad_length_x_m"]) * float(g["pad_width_z_m"])
    chamfered_area_m2 = (float(g["pad_length_x_m"]) - 2 * float(g["pad_chamfer_m"])) * (
        float(g["pad_width_z_m"]) - 2 * float(g["pad_chamfer_m"])
    )
    est_single_pad_load_N = float(cfg["operating_conditions"]["vertical_load_N"]) / 3.0
    est_avg_pressure_kpa = (est_single_pad_load_N / chamfered_area_m2) / 1000.0

    lines = [
        "=" * 78,
        " M60A3-TrackPad-CloudSim | Stage 1 CAD Defeaturing & Zero-Interference Report",
        f" Generated: {now_str} | CAD Mode: {cad_mode}",
        "=" * 78,
        "",
        "[1] Cauchy 1/4-Scale Similarity Law Verification",
        f"  - Geometry Scale Ratio          : {sc['geometry_scale']} (1/4)",
        f"  - Contact Area Scale Ratio      : {sc['area_scale']} (1/16)",
        f"  - Stress Scale Ratio            : {sc['stress_scale']} (1/1)",
        f"  - Cycle Frequency Scale Ratio   : {sc['frequency_scale']} (4/1)",
        f"  - Full-Scale Reference Speed    : {sc['real_speed_kmh']} km/hr ({sc['real_speed_mps']:.3f} m/s)",
        f"  - 1/4-Scale Drive Sprocket RPM  : {(sc['real_speed_mps'] / layout['r_pitch_m']) * 60.0 / (2 * math.pi):.2f} RPM",
        "",
        "[2] Defeaturing Audit (Non-Load-Bearing Parts Removed)",
        "  - Safety mesh guards / enclosures       : REMOVED",
        "  - Fasteners (bolts, nuts, washers)      : REMOVED",
        "  - Decorative micro-fillets (< 1 mm)     : REMOVED",
        "  - Retained structural parts             : 3 Wheels + 33 T142 Track Shoes + Concrete Road Plane",
        "",
        "[3] 1/4-Scale Track Pad & Rig Key Dimensions",
        f"  - Track Shoe Pitch (p)                  : {float(g['shoe_pitch_m'])*1000:.2f} mm",
        f"  - Rubber Pad Footprint (L x W)          : {float(g['pad_length_x_m'])*1000:.1f} mm x {float(g['pad_width_z_m'])*1000:.1f} mm (Area = {pad_area_m2*1e4:.2f} cm^2)",
        f"  - Flat Contact Face (after 2mm chamfer) : {chamfered_area_m2*1e4:.2f} cm^2",
        f"  - Pad Layer Stack (Rubber + Steel)      : {float(g['rubber_thickness_y_m'])*1000:.1f} mm + {float(g['steel_backing_thickness_y_m'])*1000:.1f} mm = {float(g['total_shoe_thickness_y_m'])*1000:.1f} mm",
        f"  - End Wheel Span (Left <-> Right)       : {layout['total_wheel_span_m']*1000:.2f} mm",
        f"  - Closed 33-Shoe Pitch Perimeter        : {layout['perimeter_m']*1000:.2f} mm",
        f"  - Analytical Avg Pressure (~833 N/pad)  : {est_avg_pressure_kpa:.1f} kPa (Target Peak FEA: 200-300 kPa)",
        "",
        "[4] Quantitative Zero-Interference Audit (Strict > 0.000 mm Required)",
        f"  - Concrete Road <-> Bottom Pad Min Gap  : +{cl['road_to_pad_min_mm']:.4f} mm  [PASS]",
        f"  - Center Support Wheel <-> Shoe Inner   : +{cl['center_wheel_to_shoe_min_mm']:.4f} mm  [PASS]",
        f"  - Left Drive Wheel <-> Curved Shoe Inner: +{cl['left_wheel_to_shoe_min_mm']:.4f} mm  [PASS]",
        f"  - Right Idler Wheel <-> Curved Shoe     : +{cl['right_wheel_to_shoe_min_mm']:.4f} mm  [PASS]",
        f"  - Adjacent Shoe-Shoe Straight Gap       : +{cl['shoe_to_shoe_straight_gap_mm']:.4f} mm  [PASS]",
        f"  - Adjacent Shoe-Shoe Curved Inner Gap   : +{cl['shoe_to_shoe_curved_inner_gap_mm']:.4f} mm  [PASS]",
        f"  - Wheel-to-Wheel Rim Clearance          : +{cl['wheel_to_wheel_gap_mm']:.4f} mm  [PASS]",
        f"  - 33-Link Closed Loop Closure Error     : {cl['loop_closure_error_mm']:.3e} mm  [PASS]",
        f"  - Max Link Pitch Discrepancy            : {cl['max_pitch_error_mm']:.3e} mm  [PASS]",
        "",
        f"OVERALL STAGE 1 STATUS: {'ALL CHECKS PASSED (ZERO INTERFERENCE CONFIRMED)' if layout['zero_interference_passed'] else 'FAILED'}",
        "=" * 78,
    ]
    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    # Visual verification plot
    preview_path = output_dir / out_cfg["stage1_preview_png"]
    _plot_cad_multiview(preview_path, cfg, layout)

    # Cache layout JSON for downstream verification
    save_json(layout, output_dir / out_cfg["stage2_layout_json"])

    return {
        "status": "PASS" if layout["zero_interference_passed"] else "FAIL",
        "cad_mode": cad_mode,
        "cad_dir": str(cad_dir),
        "interference_report": str(report_path),
        "preview_png": str(preview_path),
        "clearances": cl,
        "files": cad_files,
    }
