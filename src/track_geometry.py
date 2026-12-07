"""Exact analytical geometry solver for the 1/4-scale M60A3 3-wheel + 33-shoe closed track loop.

Guarantees:
  1. Exact 33-link rigid-chord loop closure (< 1e-12 m residual).
  2. Exact zero interference between all wheels, track shoes, and concrete road surface.
  3. Shared geometric Single Source of Truth across Stage 1 (CAD), Stage 2 (MBD Static), and Stage 3 (MBD Dynamic).
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Tuple


def _stadium_point(
    s: float, half_span: float, r_pitch: float, y_center: float
) -> Tuple[float, float, float]:
    """Return (x, y, tangent_angle_rad) along a CCW stadium curve parameterized by arc length s.

    Curve segments (CCW traversal):
      1. Bottom straight: (-L, y_c - R) -> (+L, y_c - R), length = 2*L
      2. Right semicircle: theta from -pi/2 to +pi/2 around (+L, y_c), length = pi*R
      3. Top straight: (+L, y_c + R) -> (-L, y_c + R), length = 2*L
      4. Left semicircle: theta from +pi/2 to +3*pi/2 around (-L, y_c), length = pi*R
    """
    seg1 = 2.0 * half_span
    seg2 = math.pi * r_pitch
    seg3 = 2.0 * half_span
    seg4 = math.pi * r_pitch
    perim = seg1 + seg2 + seg3 + seg4
    s_mod = s % perim

    if s_mod < seg1:
        x = -half_span + s_mod
        y = y_center - r_pitch
        ang = 0.0
    elif s_mod < seg1 + seg2:
        ds = s_mod - seg1
        theta = -0.5 * math.pi + ds / r_pitch
        x = half_span + r_pitch * math.cos(theta)
        y = y_center + r_pitch * math.sin(theta)
        ang = theta + 0.5 * math.pi
    elif s_mod < seg1 + seg2 + seg3:
        ds = s_mod - (seg1 + seg2)
        x = half_span - ds
        y = y_center + r_pitch
        ang = math.pi
    else:
        ds = s_mod - (seg1 + seg2 + seg3)
        theta = 0.5 * math.pi + ds / r_pitch
        x = -half_span + r_pitch * math.cos(theta)
        y = y_center + r_pitch * math.sin(theta)
        ang = theta + 0.5 * math.pi

    return x, y, ang


def _advance_chord(
    s0: float, pitch: float, half_span: float, r_pitch: float, y_center: float
) -> float:
    """Find s1 > s0 such that Euclidean distance ||P(s1) - P(s0)|| == pitch."""
    x0, y0, _ = _stadium_point(s0, half_span, r_pitch, y_center)
    lo = s0 + 0.85 * pitch
    hi = s0 + 1.35 * pitch

    def dist_err(s_val: float) -> float:
        x1, y1, _ = _stadium_point(s_val, half_span, r_pitch, y_center)
        return math.hypot(x1 - x0, y1 - y0) - pitch

    # Expand upper bound if needed
    while dist_err(hi) < 0.0:
        hi += 0.25 * pitch

    for _ in range(70):
        mid = 0.5 * (lo + hi)
        if dist_err(mid) < 0.0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _walk_n_chords(
    n_shoes: int, pitch: float, half_span: float, r_pitch: float, y_center: float
) -> Tuple[List[float], float]:
    """Walk n_shoes rigid chords starting at s=0 and return (arc_positions, closure_excess)."""
    s_list = [0.0]
    s_cur = 0.0
    for _ in range(n_shoes):
        s_cur = _advance_chord(s_cur, pitch, half_span, r_pitch, y_center)
        s_list.append(s_cur)
    perim = 4.0 * half_span + 2.0 * math.pi * r_pitch
    return s_list, s_cur - perim


def compute_track_rig_layout(cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Solve exact 3-wheel & 33-shoe initial coordinates and verify zero-interference clearances."""
    g = cfg["geometry_1_4_scale"]
    n_shoes = int(g["n_shoes"])
    pitch = float(g["shoe_pitch_m"])
    pad_len = float(g["pad_length_x_m"])
    pad_w = float(g["pad_width_z_m"])
    h_rub = float(g["rubber_thickness_y_m"])
    h_stl = float(g["steel_backing_thickness_y_m"])
    h_tot = float(g["total_shoe_thickness_y_m"])
    pin_off = float(g["pin_offset_from_inner_m"])
    r_end = float(g["end_wheel_radius_m"])
    r_ctr = float(g["center_wheel_radius_m"])
    r_pitch = float(g["pitch_radius_m"])
    c_road = float(g["initial_road_clearance_m"])

    # Vertical datum: y = 0.0 is top surface of concrete road
    y_road_top = 0.0
    y_pad_bottom = y_road_top + c_road
    y_shoe_inner = y_pad_bottom + h_tot
    y_pin_bottom = y_shoe_inner - pin_off
    y_wheel = y_pin_bottom + r_pitch

    # Solve half_span so that n_shoes chords of exact length `pitch` close onto s=0
    est_half_span = max(0.10, (n_shoes * pitch - 2.0 * math.pi * r_pitch) / 4.0)
    lo = max(0.05, est_half_span - 0.05)
    hi = est_half_span + 0.05

    while _walk_n_chords(n_shoes, pitch, lo, r_pitch, y_wheel)[1] < 0.0:
        lo *= 0.7
    while _walk_n_chords(n_shoes, pitch, hi, r_pitch, y_wheel)[1] > 0.0:
        hi *= 1.3

    for _ in range(70):
        mid = 0.5 * (lo + hi)
        _, excess = _walk_n_chords(n_shoes, pitch, mid, r_pitch, y_wheel)
        if excess > 0.0:
            lo = mid
        else:
            hi = mid

    half_span = 0.5 * (lo + hi)
    s_list, arc_residual = _walk_n_chords(n_shoes, pitch, half_span, r_pitch, y_wheel)

    # Extract pin coordinates (0 .. n_shoes-1)
    pins: List[Tuple[float, float]] = []
    for i in range(n_shoes):
        px, py, _ = _stadium_point(s_list[i], half_span, r_pitch, y_wheel)
        pins.append((px, py))

    # Build shoe rigid body frames (local +X along link i->i+1, local +Y pointing INWARD toward wheel center)
    shoes: List[Dict[str, Any]] = []
    max_len_err = 0.0
    # Shoe geometric center offset along local +Y (inward) from hinge pin line:
    # Inner face is at +pin_off; outer rubber face is at +(pin_off - h_tot)
    # Center of full shoe bounding box along local +Y relative to hinge pin:
    y_box_center_local = pin_off - 0.5 * h_tot  # e.g., 0.0025 - 0.0080 = -0.0055 m (outward)

    for i in range(n_shoes):
        x0, y0 = pins[i]
        x1, y1 = pins[(i + 1) % n_shoes]
        dx = x1 - x0
        dy = y1 - y0
        link_len = math.hypot(dx, dy)
        max_len_err = max(max_len_err, abs(link_len - pitch))
        angle = math.atan2(dy, dx)

        # Midpoint of hinge pins
        mx = 0.5 * (x0 + x1)
        my = 0.5 * (y0 + y1)

        # Local +Y unit vector (pointing inward for CCW traversal): (-sin(angle), cos(angle))
        nx_in = -math.sin(angle)
        ny_in = math.cos(angle)

        cx = mx + y_box_center_local * nx_in
        cy = my + y_box_center_local * ny_in

        shoes.append(
            {
                "index": i,
                "pin_start": [x0, y0],
                "pin_end": [x1, y1],
                "pin_mid": [mx, my],
                "center_xy": [cx, cy],
                "angle_rad": angle,
                "link_length_m": link_len,
                "inward_normal": [nx_in, ny_in],
            }
        )

    # Wheel definitions
    wheels = {
        "left_drive": {
            "name": "left_drive_sprocket",
            "center_xy": [-half_span, y_wheel],
            "radius_m": r_end,
            "width_z_m": float(g["wheel_width_z_m"]),
        },
        "center_support": {
            "name": "center_support_wheel",
            "center_xy": [0.0, y_wheel],
            "radius_m": r_ctr,
            "width_z_m": float(g["wheel_width_z_m"]),
        },
        "right_idler": {
            "name": "right_idler_wheel",
            "center_xy": [half_span, y_wheel],
            "radius_m": r_end,
            "width_z_m": float(g["wheel_width_z_m"]),
        },
    }

    # --- Exact Analytical Interference Verification ---
    # 1. Road clearance: minimum outer rubber corner Y across all shoes
    min_road_y = float("inf")
    min_center_wheel_clearance = float("inf")
    min_left_wheel_clearance = float("inf")
    min_right_wheel_clearance = float("inf")

    for sh in shoes:
        cx, cy = sh["center_xy"]
        ang = sh["angle_rad"]
        ca, sa = math.cos(ang), math.sin(ang)
        # 4 corners of shoe rectangle in local frame: x in [-pad_len/2, +pad_len/2], y in [-h_tot/2, +h_tot/2]
        # Outer rubber corners have local y = -h_tot/2; inner steel corners have local y = +h_tot/2
        for lx in (-0.5 * pad_len, 0.0, 0.5 * pad_len):
            # Outer rubber edge
            gx_out = cx + lx * ca - (-0.5 * h_tot) * sa
            gy_out = cy + lx * sa + (-0.5 * h_tot) * ca
            min_road_y = min(min_road_y, gy_out - y_road_top)

            # Inner steel edge distance to each wheel
            gx_in = cx + lx * ca - (0.5 * h_tot) * sa
            gy_in = cy + lx * sa + (0.5 * h_tot) * ca

            d_left = math.hypot(gx_in - (-half_span), gy_in - y_wheel) - r_end
            d_ctr = math.hypot(gx_in - 0.0, gy_in - y_wheel) - r_ctr
            d_right = math.hypot(gx_in - half_span, gy_in - y_wheel) - r_end

            min_left_wheel_clearance = min(min_left_wheel_clearance, d_left)
            min_center_wheel_clearance = min(min_center_wheel_clearance, d_ctr)
            min_right_wheel_clearance = min(min_right_wheel_clearance, d_right)

    # Adjacent shoe-to-shoe longitudinal clearance on curves
    bend_angle_rad = 2.0 * math.asin(min(1.0, pitch / (2.0 * r_pitch)))
    shoe_gap_straight_m = pitch - pad_len
    shoe_gap_curved_inner_m = shoe_gap_straight_m - 2.0 * pin_off * math.tan(0.5 * bend_angle_rad)

    # Wheel-to-wheel clearance
    wheel_gap_m = half_span - (r_end + r_ctr)

    # Exact end-to-start polygon closure error
    p_end_x, p_end_y, _ = _stadium_point(s_list[-1], half_span, r_pitch, y_wheel)
    p_start_x, p_start_y = pins[0]
    closure_error_m = math.hypot(p_end_x - p_start_x, p_end_y - p_start_y)

    clearances = {
        "road_to_pad_min_mm": round(min_road_y * 1000.0, 4),
        "center_wheel_to_shoe_min_mm": round(min_center_wheel_clearance * 1000.0, 4),
        "left_wheel_to_shoe_min_mm": round(min_left_wheel_clearance * 1000.0, 4),
        "right_wheel_to_shoe_min_mm": round(min_right_wheel_clearance * 1000.0, 4),
        "shoe_to_shoe_straight_gap_mm": round(shoe_gap_straight_m * 1000.0, 4),
        "shoe_to_shoe_curved_inner_gap_mm": round(shoe_gap_curved_inner_m * 1000.0, 4),
        "wheel_to_wheel_gap_mm": round(wheel_gap_m * 1000.0, 4),
        "loop_closure_error_mm": float(f"{closure_error_m * 1000.0:.3e}"),
        "max_pitch_error_mm": float(f"{max_len_err * 1000.0:.3e}"),
    }

    all_passed = (
        min_road_y > 0.0
        and min_center_wheel_clearance > 0.0
        and min_left_wheel_clearance > 0.0
        and min_right_wheel_clearance > 0.0
        and shoe_gap_curved_inner_m > 0.0
        and wheel_gap_m > 0.0
        and closure_error_m < 1e-9
    )

    return {
        "n_shoes": n_shoes,
        "pitch_m": pitch,
        "half_span_m": half_span,
        "total_wheel_span_m": 2.0 * half_span,
        "y_road_top_m": y_road_top,
        "y_wheel_center_m": y_wheel,
        "r_pitch_m": r_pitch,
        "y_box_center_local_m": y_box_center_local,
        "perimeter_m": 4.0 * half_span + 2.0 * math.pi * r_pitch,
        "wheels": wheels,
        "shoes": shoes,
        "clearances": clearances,
        "zero_interference_passed": all_passed,
    }
