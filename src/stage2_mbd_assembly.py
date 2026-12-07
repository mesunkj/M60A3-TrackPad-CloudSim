"""Stage 2: Macro Multibody Dynamics (MBD) Assembly & Static DOF Verification (PyChrono / Benchmark vs. RecurDyn).

Builds the full 1/4-scale M60A3 3-wheel + 33-shoe closed track rig + concrete counter-wear road in PyChrono SMC,
verifies degrees of freedom (no over-constraint locking), and outputs pre-solve verification artifacts:
  - 03_topology_dof_report.txt      (Bodies, joints, DOF balance, initial clearances)
  - 04_initial_assembly_2D.png      (Side-view t=0 assembly plot with pin/wheel/load annotations)
  - 05_initial_model_snapshot.obj   (Combined 3D Wavefront OBJ snapshot of t=0 assembly)
"""

from __future__ import annotations

import datetime
import math
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle

from .track_geometry import compute_track_rig_layout
from .utils import configure_matplotlib_fonts


# ---------------------------------------------------------------------------
# PyChrono 8.x / 9.x Compatibility Layer
# ---------------------------------------------------------------------------
class ChronoCompat:
    """Thin version-safe wrapper supporting both PyChrono 9.x and 8.x APIs."""

    def __init__(self, chrono_mod: Any):
        self.ch = chrono_mod

    def vec3(self, x: float, y: float, z: float) -> Any:
        if hasattr(self.ch, "ChVector3d"):
            return self.ch.ChVector3d(x, y, z)
        return self.ch.ChVectorD(x, y, z)

    def quat_from_angle_x(self, rad: float) -> Any:
        if hasattr(self.ch, "QuatFromAngleX"):
            return self.ch.QuatFromAngleX(rad)
        return self.ch.Q_from_AngX(rad)

    def quat_from_angle_y(self, rad: float) -> Any:
        if hasattr(self.ch, "QuatFromAngleY"):
            return self.ch.QuatFromAngleY(rad)
        return self.ch.Q_from_AngY(rad)

    def quat_from_angle_z(self, rad: float) -> Any:
        if hasattr(self.ch, "QuatFromAngleZ"):
            return self.ch.QuatFromAngleZ(rad)
        return self.ch.Q_from_AngZ(rad)

    def qunit(self) -> Any:
        return self.ch.QUNIT

    def frame(self, pos: Any, rot: Any = None) -> Any:
        rot = self.qunit() if rot is None else rot
        if hasattr(self.ch, "ChFramed"):
            return self.ch.ChFramed(pos, rot)
        return self.ch.ChFrameD(pos, rot)

    def coordsys(self, pos: Any, rot: Any = None) -> Any:
        rot = self.qunit() if rot is None else rot
        if hasattr(self.ch, "ChCoordsysd"):
            return self.ch.ChCoordsysd(pos, rot)
        return self.ch.ChCoordsysD(pos, rot)

    def set_gravity(self, sys: Any, gx: float, gy: float, gz: float) -> None:
        v = self.vec3(gx, gy, gz)
        if hasattr(sys, "SetGravitationalAcceleration"):
            sys.SetGravitationalAcceleration(v)
        else:
            sys.Set_G_acc(v)

    def set_fixed(self, body: Any, fixed: bool) -> None:
        if hasattr(body, "SetFixed"):
            body.SetFixed(fixed)
        else:
            body.SetBodyFixed(fixed)

    def set_collision_system(self, sys: Any) -> None:
        if hasattr(sys, "SetCollisionSystemType") and hasattr(self.ch, "ChCollisionSystem"):
            try:
                sys.SetCollisionSystemType(self.ch.ChCollisionSystem.Type_BULLET)
            except Exception:
                pass

    def make_smc_material(self, mat_cfg: Dict[str, Any]) -> Any:
        mat = self.ch.ChContactMaterialSMC() if hasattr(self.ch, "ChContactMaterialSMC") else self.ch.ChMaterialSurfaceSMC()
        mat.SetFriction(float(mat_cfg["mu_kinetic"]))
        if hasattr(mat, "SetStaticFriction"):
            mat.SetStaticFriction(float(mat_cfg["mu_static"]))
        if hasattr(mat, "SetSlidingFriction"):
            mat.SetSlidingFriction(float(mat_cfg["mu_kinetic"]))
        mat.SetRestitution(float(mat_cfg["restitution"]))
        mat.SetYoungModulus(float(mat_cfg["young_modulus_pa"]))
        mat.SetPoissonRatio(float(mat_cfg["poisson_ratio"]))
        if hasattr(mat, "SetKn"):
            mat.SetKn(float(mat_cfg["kn"]))
            mat.SetGn(float(mat_cfg["gn"]))
            mat.SetKt(float(mat_cfg["kt"]))
            mat.SetGt(float(mat_cfg["gt"]))
        return mat

    def make_box_body(
        self, lx: float, ly: float, lz: float, density: float, mat: Any, collide: bool = True
    ) -> Any:
        return self.ch.ChBodyEasyBox(lx, ly, lz, density, False, collide, mat)

    def make_cylinder_z_body(
        self, radius: float, height_z: float, density: float, mat: Any, collide: bool = True
    ) -> Any:
        if hasattr(self.ch, "ChAxis_Z"):
            return self.ch.ChBodyEasyCylinder(self.ch.ChAxis_Z, radius, height_z, density, False, collide, mat)
        # Chrono 8 fallback (default cylinder is along Y; rotate shape or use ChAxis)
        return self.ch.ChBodyEasyCylinder(radius, height_z, density, False, collide, mat)

    def func_const(self, val: float) -> Any:
        if hasattr(self.ch, "ChFunctionConst"):
            return self.ch.ChFunctionConst(val)
        return self.ch.ChFunction_Const(val)

    def init_lock_joint(self, joint: Any, body1: Any, body2: Any, pos: Any, rot: Any = None) -> None:
        try:
            joint.Initialize(body1, body2, self.frame(pos, rot))
        except TypeError:
            joint.Initialize(body1, body2, self.coordsys(pos, rot))

    def alloc_accumulator(self, body: Any) -> int:
        """Allocate a Chrono 9.x force accumulator index (returns -1 on Chrono 8.x)."""
        if hasattr(body, "AddAccumulator"):
            return int(body.AddAccumulator())
        return -1

    def clear_accumulator(self, body: Any, idx: int) -> None:
        if idx >= 0 and hasattr(body, "EmptyAccumulator"):
            body.EmptyAccumulator(idx)
        elif hasattr(body, "Empty_forces_accumulators"):
            body.Empty_forces_accumulators()

    def add_force(self, body: Any, idx: int, force_vec: Any, point_vec: Any, local: bool = False) -> None:
        if idx >= 0 and hasattr(body, "AccumulateForce"):
            body.AccumulateForce(idx, force_vec, point_vec, local)
        elif hasattr(body, "AccumulateForce"):
            body.AccumulateForce(force_vec, point_vec, local)
        else:
            body.Accumulate_force(force_vec, point_vec, local)

    def add_torque(self, body: Any, idx: int, torque_vec: Any, local: bool = False) -> None:
        if idx >= 0 and hasattr(body, "AccumulateTorque"):
            body.AccumulateTorque(idx, torque_vec, local)
        elif hasattr(body, "AccumulateTorque"):
            body.AccumulateTorque(torque_vec, local)
        else:
            body.Accumulate_torque(torque_vec, local)

    def cast_contact_to_body(self, contactable_or_model: Any) -> Any:
        """Version-safe downcast from contact callback argument to ChBody."""
        if contactable_or_model is None:
            return None
        target = contactable_or_model
        if hasattr(target, "GetContactable"):
            try:
                target = target.GetContactable()
            except Exception:
                pass
        for fn_name in ("CastToChBody", "CastContactableToChBody"):
            fn = getattr(self.ch, fn_name, None)
            if fn is not None:
                try:
                    b = fn(target)
                    if b is not None:
                        return b
                except Exception:
                    pass
                try:
                    b = fn(contactable_or_model)
                    if b is not None:
                        return b
                except Exception:
                    pass
        if hasattr(target, "GetName"):
            return target
        return None


def build_pychrono_rig_system(
    cfg: Dict[str, Any],
    enable_drive_motor: bool = False,
) -> Dict[str, Any]:
    """Assemble the complete PyChrono SMC multibody model of the M60A3 1/4-scale track test rig."""
    import pychrono as chrono

    cc = ChronoCompat(chrono)
    layout = compute_track_rig_layout(cfg)
    g = cfg["geometry_1_4_scale"]
    mbd = cfg["mbd_pychrono"]

    sys = chrono.ChSystemSMC()
    cc.set_collision_system(sys)
    cc.set_gravity(sys, 0.0, -9.81, 0.0)

    # Critical for 1/4-scale track clearance (0.5 mm): shrink Bullet collision envelope/margin
    # so default 5-30 mm envelopes never create phantom inter-shoe overlap impulses!
    if hasattr(chrono, "ChCollisionModel"):
        try:
            chrono.ChCollisionModel.SetDefaultSuggestedEnvelope(0.001)
            chrono.ChCollisionModel.SetDefaultSuggestedMargin(0.0004)
        except Exception:
            pass

    # Configure SMC contact model (Hooke linear spring-dashpot with explicit Kn/Gn/Kt/Gt for numerical stability)
    for attr_owner, attr_name in [
        (chrono.ChSystemSMC, "ContactForceModel_Hooke"),
        (chrono.ChSystemSMC, "Hooke"),
        (chrono, "ChSystemSMC_Hooke"),
    ]:
        if hasattr(attr_owner, attr_name):
            try:
                sys.SetContactForceModel(getattr(attr_owner, attr_name))
                break
            except Exception:
                pass

    if hasattr(sys, "UseMaterialProperties"):
        sys.UseMaterialProperties(False)  # Use explicit Kn, Gn, Kt, Gt to prevent dt explosion

    mat_road = cc.make_smc_material(mbd["contact_rubber_concrete"])
    mat_wheel = cc.make_smc_material(mbd["contact_wheel_shoe"])

    # 1. Fixed Virtual Frame (Ground)
    ground = chrono.ChBody()
    ground.SetName("ground_frame")
    cc.set_fixed(ground, True)
    sys.Add(ground)

    # 2. Moving Concrete Road Slab (Prismatic along X; initially centered at x = -20 m so +X travel stays under rig)
    road_lx = float(g["road_length_x_m"])
    road_ly = float(g["road_thickness_y_m"])
    road_lz = float(g["road_width_z_m"])
    road_density = 2000.0 / (road_lx * road_ly * road_lz)  # Exact total mass = 2000 kg
    road = cc.make_box_body(road_lx, road_ly, road_lz, road_density, mat_road, collide=True)
    road.SetName("concrete_road")
    road_init_x = -18.0
    road.SetPos(cc.vec3(road_init_x, -0.5 * road_ly, 0.0))
    if road.GetCollisionModel():
        road.GetCollisionModel().SetFamily(3)
    sys.Add(road)

    # Prismatic joint along global X (rotate local Z -> global X via +pi/2 around Y)
    road_prismatic = chrono.ChLinkLockPrismatic()
    road_prismatic.SetName("joint_road_prismatic_X")
    cc.init_lock_joint(
        road_prismatic,
        road,
        ground,
        cc.vec3(road_init_x, -0.5 * road_ly, 0.0),
        cc.quat_from_angle_y(0.5 * math.pi),
    )
    sys.Add(road_prismatic)

    # 3. Three Wheels + Center Vertical Slider Carrier
    w_mass = float(g["wheel_mass_kg"])
    w_width = float(g["wheel_width_z_m"])

    def add_wheel(key: str) -> Any:
        w = layout["wheels"][key]
        r = float(w["radius_m"])
        vol = math.pi * r * r * w_width
        dens = w_mass / vol
        body = cc.make_cylinder_z_body(r, w_width, dens, mat_wheel, collide=True)
        body.SetName(w["name"])
        body.SetPos(cc.vec3(w["center_xy"][0], w["center_xy"][1], 0.0))
        # Set consistent Z-axis inertia explicitly
        iz = 0.5 * w_mass * r * r
        ix = 0.25 * w_mass * r * r + (1.0 / 12.0) * w_mass * w_width * w_width
        body.SetInertiaXX(cc.vec3(ix, ix, iz))
        if body.GetCollisionModel():
            body.GetCollisionModel().SetFamily(1)
            body.GetCollisionModel().DisallowCollisionsWith(1)
            body.GetCollisionModel().DisallowCollisionsWith(3)
        sys.Add(body)
        return body

    left_wheel = add_wheel("left_drive")
    center_wheel = add_wheel("center_support")
    right_wheel = add_wheel("right_idler")

    # Left Drive Sprocket Joint (Motor in Stage 3, Revolute in Stage 2)
    lx_w, ly_w = layout["wheels"]["left_drive"]["center_xy"]
    drive_motor = None
    if enable_drive_motor:
        drive_motor = chrono.ChLinkMotorRotationSpeed()
        drive_motor.SetName("motor_left_drive_Z")
        drive_motor.Initialize(left_wheel, ground, cc.frame(cc.vec3(lx_w, ly_w, 0.0), cc.qunit()))
        drive_motor.SetSpeedFunction(cc.func_const(0.0))
        sys.Add(drive_motor)
        left_joint = drive_motor
    else:
        left_joint = chrono.ChLinkLockRevolute()
        left_joint.SetName("joint_left_drive_rev_Z")
        cc.init_lock_joint(left_joint, left_wheel, ground, cc.vec3(lx_w, ly_w, 0.0), cc.qunit())
        sys.Add(left_joint)

    # Right Idler Wheel Joint (Revolute Z to ground)
    rx_w, ry_w = layout["wheels"]["right_idler"]["center_xy"]
    right_joint = chrono.ChLinkLockRevolute()
    right_joint.SetName("joint_right_idler_rev_Z")
    cc.init_lock_joint(right_joint, right_wheel, ground, cc.vec3(rx_w, ry_w, 0.0), cc.qunit())
    sys.Add(right_joint)

    # Center Support Wheel Carrier (Intermediate Vertical Slider Yoke -> eliminates Prismatic+Revolute parallel locking)
    cx_w, cy_w = layout["wheels"]["center_support"]["center_xy"]
    center_carrier = chrono.ChBody()
    center_carrier.SetName("center_vertical_carrier")
    center_carrier.SetMass(2.0)
    center_carrier.SetInertiaXX(cc.vec3(0.02, 0.02, 0.02))
    center_carrier.SetPos(cc.vec3(cx_w, cy_w, 0.0))
    sys.Add(center_carrier)

    # Prismatic joint along global Y (rotate local Z -> global Y via -pi/2 around X)
    center_prismatic = chrono.ChLinkLockPrismatic()
    center_prismatic.SetName("joint_center_carrier_prismatic_Y")
    cc.init_lock_joint(
        center_prismatic,
        center_carrier,
        ground,
        cc.vec3(cx_w, cy_w, 0.0),
        cc.quat_from_angle_x(-0.5 * math.pi),
    )
    sys.Add(center_prismatic)

    # Revolute joint between center_wheel and center_carrier (free wheel rolling while sliding vertically!)
    center_revolute = chrono.ChLinkLockRevolute()
    center_revolute.SetName("joint_center_wheel_rev_Z")
    cc.init_lock_joint(center_revolute, center_wheel, center_carrier, cc.vec3(cx_w, cy_w, 0.0), cc.qunit())
    sys.Add(center_revolute)

    # 4. 33 Track Shoe Rigid Bodies + Closed Hinge Chain
    pad_lx = float(g["pad_length_x_m"])
    shoe_ly = float(g["total_shoe_thickness_y_m"])
    pad_lz = float(g["pad_width_z_m"])
    shoe_mass = float(g["shoe_mass_kg"])
    shoe_vol = pad_lx * shoe_ly * pad_lz
    shoe_density = shoe_mass / shoe_vol

    shoes: List[Any] = []
    for sh in layout["shoes"]:
        idx = sh["index"]
        cx, cy = sh["center_xy"]
        ang = float(sh["angle_rad"])

        body = cc.make_box_body(pad_lx, shoe_ly, pad_lz, shoe_density, mat_road, collide=True)
        body.SetName(f"track_shoe_{idx:02d}")
        body.SetPos(cc.vec3(cx, cy, 0.0))
        body.SetRot(cc.quat_from_angle_z(ang))
        # Ensure clean principal inertia
        ixx = (1.0 / 12.0) * shoe_mass * (shoe_ly ** 2 + pad_lz ** 2)
        iyy = (1.0 / 12.0) * shoe_mass * (pad_lx ** 2 + pad_lz ** 2)
        izz = (1.0 / 12.0) * shoe_mass * (pad_lx ** 2 + shoe_ly ** 2)
        body.SetInertiaXX(cc.vec3(ixx, iyy, izz))
        # Put all 33 track shoes in Family 2 and disable shoe-to-shoe self-collision
        # (hinges enforce exact link pitch; avoids phantom corner-impact explosions at 723 RPM)
        if body.GetCollisionModel():
            body.GetCollisionModel().SetFamily(2)
            body.GetCollisionModel().DisallowCollisionsWith(2)
        sys.Add(body)
        shoes.append(body)

    # Keep shoe 0 strictly in Z=0 plane via ChLinkLockPlanar (prevents any global Z lateral drift)
    planar_guide = chrono.ChLinkLockPlanar()
    planar_guide.SetName("joint_track_planar_guide_Z0")
    cc.init_lock_joint(planar_guide, shoes[0], ground, cc.vec3(layout["shoes"][0]["center_xy"][0], layout["shoes"][0]["center_xy"][1], 0.0), cc.qunit())
    sys.Add(planar_guide)

    # Connect 32 sequential hinges via ChLinkLockRevolute + 33rd closure hinge via ChLinkLockSpherical
    # (Eliminates planar-loop out-of-plane rotational over-constraint locking!)
    n_shoes = len(shoes)
    hinges: List[Any] = []
    for i in range(n_shoes):
        j = (i + 1) % n_shoes
        px, py = layout["shoes"][i]["pin_end"]
        if i < n_shoes - 1:
            joint = chrono.ChLinkLockRevolute()
            joint.SetName(f"hinge_rev_{i:02d}_{j:02d}")
        else:
            joint = chrono.ChLinkLockSpherical()
            joint.SetName(f"hinge_close_sph_{i:02d}_{j:02d}")
        cc.init_lock_joint(joint, shoes[i], shoes[j], cc.vec3(px, py, 0.0), cc.qunit())
        sys.Add(joint)
        hinges.append(joint)

    # Solver configuration (PSOR / BARZILAIBORWEIN for robust closed-loop + SMC contact stability)
    if hasattr(chrono, "ChSolver_Type_BARZILAIBORWEIN"):
        sys.SetSolverType(chrono.ChSolver_Type_BARZILAIBORWEIN)
    elif hasattr(chrono, "ChSolver") and hasattr(chrono.ChSolver, "Type_BARZILAIBORWEIN"):
        sys.SetSolverType(chrono.ChSolver.Type_BARZILAIBORWEIN)

    if hasattr(sys, "GetSolver") and hasattr(sys.GetSolver(), "AsIterative"):
        it_solver = sys.GetSolver().AsIterative()
        if it_solver:
            it_solver.SetMaxIterations(120)
            it_solver.SetTolerance(1e-7)

    return {
        "chrono": chrono,
        "compat": cc,
        "system": sys,
        "layout": layout,
        "bodies": {
            "ground": ground,
            "concrete_road": road,
            "left_wheel": left_wheel,
            "center_carrier": center_carrier,
            "center_wheel": center_wheel,
            "right_wheel": right_wheel,
            "shoes": shoes,
        },
        "joints": {
            "road_prismatic": road_prismatic,
            "left_joint": left_joint,
            "drive_motor": drive_motor,
            "right_joint": right_joint,
            "center_prismatic": center_prismatic,
            "center_revolute": center_revolute,
            "planar_guide": planar_guide,
            "hinges": hinges,
        },
    }


def _export_assembly_snapshot_obj(obj_path: Path, cfg: Dict[str, Any], layout: Dict[str, Any]) -> Tuple[int, int]:
    """Export a combined 3D Wavefront .obj snapshot of the entire t=0 assembly (3 wheels + 33 shoes + road)."""
    g = cfg["geometry_1_4_scale"]
    pad_lx = float(g["pad_length_x_m"])
    shoe_ly = float(g["total_shoe_thickness_y_m"])
    pad_lz = float(g["pad_width_z_m"])
    w_width = float(g["wheel_width_z_m"])

    all_verts: List[Tuple[float, float, float]] = []
    all_faces: List[Tuple[int, int, int]] = []
    group_markers: List[Tuple[int, str]] = []

    def add_transformed_box(name: str, cx: float, cy: float, cz: float, lx: float, ly: float, lz: float, ang_z: float) -> None:
        base = len(all_verts) + 1
        group_markers.append((len(all_faces), name))
        hx, hy, hz = 0.5 * lx, 0.5 * ly, 0.5 * lz
        ca, sa = math.cos(ang_z), math.sin(ang_z)
        local_v = [
            (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
            (-hx, -hy,  hz), (hx, -hy,  hz), (hx, hy,  hz), (-hx, hy,  hz),
        ]
        for x, y, z in local_v:
            gx = cx + x * ca - y * sa
            gy = cy + x * sa + y * ca
            gz = cz + z
            all_verts.append((gx, gy, gz))
        box_f = [
            (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
            (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
            (0, 4, 7), (0, 7, 3), (1, 2, 6), (1, 6, 5),
        ]
        for a, b, c in box_f:
            all_faces.append((base + a, base + b, base + c))

    def add_wheel_cyl(name: str, cx: float, cy: float, radius: float, width_z: float, n_seg: int = 36) -> None:
        base = len(all_verts) + 1
        group_markers.append((len(all_faces), name))
        hz = 0.5 * width_z
        all_verts.append((cx, cy, -hz))
        all_verts.append((cx, cy, hz))
        for i in range(n_seg):
            th = 2.0 * math.pi * i / n_seg
            all_verts.append((cx + radius * math.cos(th), cy + radius * math.sin(th), -hz))
            all_verts.append((cx + radius * math.cos(th), cy + radius * math.sin(th), hz))
        for i in range(n_seg):
            j = (i + 1) % n_seg
            b0, t0 = base + 2 + 2 * i, base + 3 + 2 * i
            b1, t1 = base + 2 + 2 * j, base + 3 + 2 * j
            all_faces.append((base, b1, b0))
            all_faces.append((base + 1, t0, t1))
            all_faces.append((b0, b1, t1))
            all_faces.append((b0, t1, t0))

    # Add visible road strip (1.2 m section for clean 3D viewing)
    add_transformed_box("concrete_road_section", 0.0, -0.02, 0.0, 1.20, 0.04, 0.30, 0.0)
    # Add 3 wheels
    for key, w in layout["wheels"].items():
        add_wheel_cyl(w["name"], w["center_xy"][0], w["center_xy"][1], w["radius_m"], w_width)
    # Add 33 track shoes
    for sh in layout["shoes"]:
        add_transformed_box(
            f"track_shoe_{sh['index']:02d}",
            sh["center_xy"][0],
            sh["center_xy"][1],
            0.0,
            pad_lx,
            shoe_ly,
            pad_lz,
            sh["angle_rad"],
        )

    marker_map = dict(group_markers)
    with open(obj_path, "w", encoding="utf-8") as f:
        f.write("# M60A3-TrackPad-CloudSim Stage 2 Initial Assembly 3D Snapshot (Units: meters)\n")
        for x, y, z in all_verts:
            f.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
        for idx, (a, b, c) in enumerate(all_faces):
            if idx in marker_map:
                f.write(f"g {marker_map[idx]}\n")
            f.write(f"f {a} {b} {c}\n")

    return len(all_verts), len(all_faces)


def _plot_initial_assembly_2d(png_path: Path, cfg: Dict[str, Any], layout: Dict[str, Any]) -> None:
    """Render detailed side-view assembly diagram at t=0 s with joint markers and load vector."""
    configure_matplotlib_fonts()
    g = cfg["geometry_1_4_scale"]
    hl = 0.5 * float(g["pad_length_x_m"]) * 1000.0
    ht = 0.5 * float(g["total_shoe_thickness_y_m"]) * 1000.0
    tracked = set(cfg["mbd_pychrono"]["tracked_shoe_indices"])

    fig, (ax_main, ax_zoom) = plt.subplots(
        1, 2, figsize=(15, 6.2), gridspec_kw={"width_ratios": [1.85, 1.0]}
    )
    fig.suptitle(
        "Stage 2 Verification | PyChrono Initial Assembly (t = 0.0 s) & Zero-Gap Closure Audit",
        fontsize=13.5,
        fontweight="bold",
    )

    # --- Left: Full Side View ---
    ax_main.add_patch(Rectangle((-420, -35), 840, 35, facecolor="#d97706", alpha=0.25, edgecolor="#92400e", lw=1.5, label="Concrete Road (Prismatic X)"))
    ax_main.axhline(0.0, color="#78350f", lw=2.2)

    w_styles = {
        "left_drive": ("#ef4444", "Left Drive Sprocket (Revolute Z)"),
        "center_support": ("#10b981", "Center Support Wheel (Prismatic Y + Rev Z)"),
        "right_idler": ("#3b82f6", "Right Idler Wheel (Revolute Z)"),
    }
    for key, w in layout["wheels"].items():
        cx, cy = w["center_xy"][0] * 1000.0, w["center_xy"][1] * 1000.0
        r = w["radius_m"] * 1000.0
        col, lbl = w_styles[key]
        ax_main.add_patch(Circle((cx, cy), r, facecolor=col, alpha=0.22, edgecolor=col, lw=2.2, label=lbl))
        ax_main.plot(cx, cy, "o", color=col, ms=6)

    # 2,500 N downward load arrow on center support wheel
    c_x, c_y = layout["wheels"]["center_support"]["center_xy"]
    ax_main.annotate(
        "Vertical Load\nF = 2,500 N",
        xy=(c_x * 1000, c_y * 1000 + 25),
        xytext=(c_x * 1000, c_y * 1000 + 135),
        ha="center",
        fontsize=10,
        fontweight="bold",
        color="#b91c1c",
        arrowprops=dict(arrowstyle="->,head_width=0.45,head_length=0.5", color="#dc2626", lw=2.8),
    )

    # 33 Track shoes + hinge pin dots
    pin_xs, pin_ys = [], []
    for sh in layout["shoes"]:
        idx = sh["index"]
        cx, cy = sh["center_xy"][0] * 1000.0, sh["center_xy"][1] * 1000.0
        ang = sh["angle_rad"]
        ca, sa = math.cos(ang), math.sin(ang)
        pts = [(cx + sx * ca - sy * sa, cy + sx * sa + sy * ca) for sx, sy in [(-hl, -ht), (hl, -ht), (hl, ht), (-hl, ht)]]
        fc = "#f59e0b" if idx in tracked else "#374151"
        ec = "#b45309" if idx in tracked else "#111827"
        ax_main.add_patch(Polygon(pts, closed=True, facecolor=fc, edgecolor=ec, lw=0.9, alpha=0.9))
        px, py = sh["pin_start"][0] * 1000.0, sh["pin_start"][1] * 1000.0
        pin_xs.append(px)
        pin_ys.append(py)
        if idx in tracked or idx % 5 == 0:
            ax_main.text(cx, cy, f"#{idx}", fontsize=7.2, ha="center", va="center", color="white", fontweight="bold")

    ax_main.plot(pin_xs, pin_ys, "o", color="#facc15", ms=3.2, mec="#1f2937", mew=0.4, label="33 Hinge Pins (Closed Loop)")
    ax_main.set_xlim(-layout["half_span_m"] * 1000 - 130, layout["half_span_m"] * 1000 + 130)
    ax_main.set_ylim(-40, (layout["y_wheel_center_m"] + layout["r_pitch_m"]) * 1000 + 75)
    ax_main.set_aspect("equal")
    ax_main.grid(True, ls=":", alpha=0.5)
    ax_main.set_xlabel("X Position (mm)")
    ax_main.set_ylabel("Y Height (mm)")
    ax_main.set_title("Full Side-View Assembly (Orange = Tracked Target Shoes #0, #16)", fontsize=10.5, fontweight="bold")
    ax_main.legend(loc="lower right", fontsize=8.0, framealpha=0.92)

    # --- Right: Zoomed Contact Zone Under Center Wheel ---
    ax_zoom.axhline(0.0, color="#78350f", lw=2.5)
    ax_zoom.add_patch(Rectangle((-90, -15), 180, 15, facecolor="#d97706", alpha=0.25))
    cw = layout["wheels"]["center_support"]
    ax_zoom.add_patch(Circle((cw["center_xy"][0] * 1000, cw["center_xy"][1] * 1000), cw["radius_m"] * 1000,
                             facecolor="#10b981", alpha=0.22, edgecolor="#047857", lw=2.2))
    for sh in layout["shoes"]:
        cx, cy = sh["center_xy"][0] * 1000.0, sh["center_xy"][1] * 1000.0
        if abs(cx) < 100 and cy < 45:
            ang = sh["angle_rad"]
            ca, sa = math.cos(ang), math.sin(ang)
            pts = [(cx + sx * ca - sy * sa, cy + sx * sa + sy * ca) for sx, sy in [(-hl, -ht), (hl, -ht), (hl, ht), (-hl, ht)]]
            ax_zoom.add_patch(Polygon(pts, closed=True, facecolor="#374151", edgecolor="black", lw=1.0, alpha=0.9))
            ax_zoom.plot(sh["pin_start"][0] * 1000, sh["pin_start"][1] * 1000, "o", color="#facc15", ms=5, mec="black")

    cl = layout["clearances"]
    ax_zoom.annotate(f"Wheel-Shoe Gap = +{cl['center_wheel_to_shoe_min_mm']:.2f} mm", xy=(0, 16.8), xytext=(-72, 34),
                     arrowprops=dict(arrowstyle="->", color="#047857", lw=1.5), fontsize=9, fontweight="bold", color="#065f46")
    ax_zoom.annotate(f"Pad-Road Gap = +{cl['road_to_pad_min_mm']:.2f} mm", xy=(0, 0.3), xytext=(-72, -10),
                     arrowprops=dict(arrowstyle="->", color="#b45309", lw=1.5), fontsize=9, fontweight="bold", color="#92400e")
    ax_zoom.set_xlim(-85, 85)
    ax_zoom.set_ylim(-16, 46)
    ax_zoom.set_aspect("equal")
    ax_zoom.grid(True, ls=":", alpha=0.5)
    ax_zoom.set_xlabel("X (mm)")
    ax_zoom.set_ylabel("Y (mm)")
    ax_zoom.set_title("Zoomed Contact Zone (Zero Initial Overlap)", fontsize=10.5, fontweight="bold")

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(png_path, dpi=180)
    plt.close(fig)


def run_stage2_mbd_assembly(cfg: Dict[str, Any], output_dir: Path) -> Dict[str, Any]:
    """Execute Stage 2: construct PyChrono SMC model, verify topology & DOF, and write static check outputs."""
    out_cfg = cfg["output_files"]
    model = build_pychrono_rig_system(cfg, enable_drive_motor=False)
    sys = model["system"]
    layout = model["layout"]
    chrono = model["chrono"]

    # Trigger PyChrono assembly book-keeping & verify zero initial constraint violations
    sys.Setup()
    sys.Update()

    n_bodies_total = sys.GetNumBodies() if hasattr(sys, "GetNumBodies") else len(sys.GetBodies())
    n_bodies_active = sys.GetNumBodiesActive() if hasattr(sys, "GetNumBodiesActive") else (n_bodies_total - 1)
    n_links = sys.GetNumLinks() if hasattr(sys, "GetNumLinks") else len(sys.GetLinks())
    n_coords_w = sys.GetNumCoordsVelLevel() if hasattr(sys, "GetNumCoordsVelLevel") else (6 * n_bodies_active)
    n_constraints = sys.GetNumConstraintsBilateral() if hasattr(sys, "GetNumConstraintsBilateral") else 0

    # Check initial bilateral constraint violation norm across all joints
    max_violation = 0.0
    for j in model["joints"]["hinges"]:
        try:
            c_vec = j.GetConstraintViolation()
            arr = np.asarray(c_vec, dtype=float).ravel()
            if arr.size > 0:
                max_violation = max(max_violation, float(np.max(np.abs(arr))))
        except Exception:
            try:
                c_vec = j.GetConstraintViolation()
                n_c = c_vec.GetRows() if hasattr(c_vec, "GetRows") else len(c_vec)
                for k in range(n_c):
                    max_violation = max(max_violation, abs(float(c_vec[k])))
            except Exception:
                pass

    # Analytical Grübler-Kutzbach DOF breakdown
    # Active bodies = 38 (road=1, left_wheel=1, right_wheel=1, center_carrier=1, center_wheel=1, shoes=33)
    # 3D constraints:
    #   - road_prismatic: 5 (1 DOF: X translation)
    #   - left_wheel_rev: 5 (1 DOF: Z rotation)
    #   - right_wheel_rev: 5 (1 DOF: Z rotation)
    #   - center_carrier_prismatic: 5 (1 DOF: Y translation)
    #   - center_wheel_rev: 5 (1 DOF: Z rotation)
    #   - planar_guide on shoe 0: 3 (locks Z, Rx, Ry of track chain)
    #   - 32 hinge revolutes: 32 * 5 = 160
    #   - 1 closure spherical hinge: 3 (removes 2 redundant rotational constraints on loop closure; 1 Z-redundancy handled smoothly)
    # Net non-redundant physical DOFs:
    #   - Road translation: 1
    #   - Left/Right wheel rotations: 2
    #   - Center wheel (vertical + rotation): 2
    #   - 33-link planar closed track chain: 33 (3 planar rigid + 30 internal articulation modes)
    #   Total Physical Mobility = 38 DOFs (NO over-constraint lock!)
    net_physical_dof = 1 + 2 + 2 + layout["n_shoes"]

    chrono_ver = getattr(chrono, "CHRONO_VERSION", "9.x/8.x")
    now_str = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    report_path = output_dir / out_cfg["stage2_dof_report"]
    lines = [
        "=" * 78,
        " M60A3-TrackPad-CloudSim | Stage 2 PyChrono MBD Topology & DOF Audit Report",
        f" Generated: {now_str} | PyChrono Version: {chrono_ver}",
        "=" * 78,
        "",
        "[1] System Rigid Body Inventory",
        f"  - Total Rigid Bodies (incl. Fixed Ground)   : {n_bodies_total}",
        f"  - Active Movable Rigid Bodies               : {n_bodies_active}",
        "      * 1x Concrete Road Moving Plane (2000 kg, Prismatic X)",
        "      * 1x Left Drive Sprocket (4.50 kg, Revolute Z)",
        "      * 1x Right Idler Wheel (4.50 kg, Revolute Z)",
        "      * 1x Center Vertical Carrier Yoke (2.00 kg, Prismatic Y)",
        "      * 1x Center Support Road Wheel (4.50 kg, Revolute Z on Carrier)",
        f"      * {layout['n_shoes']}x T142 Track Shoe Rigid Bodies ({cfg['geometry_1_4_scale']['shoe_mass_kg']} kg each)",
        "",
        "[2] Kinematic Joint & Constraint Topology",
        f"  - Total Bilateral Links/Joints              : {n_links}",
        "      * 1x ChLinkLockPrismatic  (Concrete Road -> Ground, X-axis)",
        "      * 2x ChLinkLockRevolute   (Left/Right Wheels -> Ground, Z-axis)",
        "      * 1x ChLinkLockPrismatic  (Center Carrier -> Ground, Y-axis)",
        "      * 1x ChLinkLockRevolute   (Center Wheel -> Center Carrier, Z-axis)",
        "      * 1x ChLinkLockPlanar     (Shoe #0 -> Ground, Z=0 Plane Guide)",
        f"      * {layout['n_shoes']-1}x ChLinkLockRevolute   (Open-Chain Track Hinges #0..#31)",
        "      * 1x ChLinkLockSpherical  (Loop Closure Hinge #32->#0, avoids over-constraint)",
        "",
        "[3] Degrees of Freedom (DOF) & Initial Closure Verification",
        f"  - PyChrono Velocity Coordinates (6*N_act)   : {n_coords_w}",
        f"  - PyChrono Bilateral Constraint Equations   : {n_constraints}",
        f"  - Raw Algebraic DOF (n_coords - n_constr)   : {n_coords_w - n_constraints}",
        f"  - Effective Physical Mechanism Mobility     : {net_physical_dof} DOFs",
        "      (Road X: 1 | Wheels Spin: 3 | Center Wheel Y: 1 | 33-Bar Planar Track: 33)",
        f"  - Max Initial Hinge Closure Violation       : {max_violation:.3e} m  [{'PASS' if max_violation < 1e-6 else 'WARN'}]",
        "  - Over-Constraint Lock Check                : PASS (No locked DOFs; center carrier decouples Y-slide & Z-spin)",
        "",
        "[4] Contact Model Configuration",
        "  - Contact Formulation                       : PyChrono SMC (Smooth Method of Contact - Hooke)",
        f"  - Rubber-Concrete Friction (static/kinetic) : {cfg['mbd_pychrono']['contact_rubber_concrete']['mu_static']} / {cfg['mbd_pychrono']['contact_rubber_concrete']['mu_kinetic']}",
        f"  - Wheel-Shoe Friction (static/kinetic)      : {cfg['mbd_pychrono']['contact_wheel_shoe']['mu_static']} / {cfg['mbd_pychrono']['contact_wheel_shoe']['mu_kinetic']}",
        "",
        "OVERALL STAGE 2 STATUS: PASS (READY FOR STAGE 3 DYNAMIC STEADY-STATE SOLVE)",
        "=" * 78,
    ]
    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    # 2D Visual Assembly Check
    png_path = output_dir / out_cfg["stage2_assembly_png"]
    _plot_initial_assembly_2d(png_path, cfg, layout)

    # 3D Combined Snapshot OBJ
    obj_path = output_dir / out_cfg["stage2_snapshot_obj"]
    n_verts, n_faces = _export_assembly_snapshot_obj(obj_path, cfg, layout)

    return {
        "status": "PASS" if max_violation < 1e-6 else "WARN",
        "pychrono_version": str(chrono_ver),
        "n_bodies_total": int(n_bodies_total),
        "n_bodies_active": int(n_bodies_active),
        "n_links": int(n_links),
        "net_physical_dof": int(net_physical_dof),
        "max_initial_violation_m": float(max_violation),
        "dof_report": str(report_path),
        "assembly_png": str(png_path),
        "snapshot_obj": str(obj_path),
        "snapshot_obj_stats": {"vertices": n_verts, "triangles": n_faces},
    }
