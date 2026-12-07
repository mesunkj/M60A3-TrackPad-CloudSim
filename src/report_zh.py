"""Plain-language Traditional Chinese summary printers for all 5 simulation stages."""

from __future__ import annotations

from typing import Any, Dict


def print_stage1_zh(res: Dict[str, Any]) -> None:
    """Print beginner-friendly Chinese engineering explanation of Stage 1 outputs."""
    print("=" * 72)
    print(" 【階段一執行結果｜白話中文解讀】CAD 前處理與零干涉檢核")
    print("=" * 72)
    status_zh = "通過（全部零件零干涉、尺寸縮尺正確）" if res.get("status") == "PASS" else "需檢查"
    mode_zh = (
        "程式參數化自動建模（Gmsh OpenCASCADE 核心）"
        if res.get("cad_mode") == "PARAMETRIC_GMSH_OCC"
        else f"外部自訂 CAD 匯入（{res.get('cad_mode')}）"
    )
    print(f"  ● 整體檢核狀態：{res.get('status')} — {status_zh}")
    print(f"  ● 幾何建立方式：{mode_zh}")
    print(f"  ● 檔案儲存位置：{res.get('cad_dir')}")

    files = res.get("files", {})
    step = files.get("T142_pad_1_4_scale.step", {})
    if isinstance(step, dict) and "total_volume_mm3" in step:
        print("\n  [1] 單一 T142 履帶膠塊 3D 實體檔（T142_pad_1_4_scale.step，供階段四有限元素切網格）")
        print(f"      - 尺寸單位：{step.get('units', 'mm')}（毫米），包含 {step.get('n_volumes')} 個貼合實體（橡膠層＋鋼背板）")
        print(f"      - 單塊總體積：{step['total_volume_mm3']:,.2f} mm³（約 {step['total_volume_mm3']/1000:.2f} cm³）")
        print(f"      - 名義底面投影面積：{step['nominal_footprint_mm2']:,.1f} mm²（{step['nominal_footprint_mm2']/100:.2f} cm²，40×95 mm）")
        print(f"      - 實際平底接地接觸面積：{step['contact_area_flat_mm2']:,.1f} mm²（{step['contact_area_flat_mm2']/100:.2f} cm²，扣除四周 2 mm 防崩角倒角）")
        for v in step.get("volumes", []):
            p_zh = "橡膠本體（與水泥路面摩擦磨耗層）" if v["part"] == "RUBBER_PAD" else "鋼質背板（螺栓鎖附於履帶片之剛性骨架）"
            com = v["com_mm"]
            print(
                f"      - 實體 #{v['tag']}【{p_zh}】：體積 {v['volume_mm3']:,.2f} mm³，"
                f"質心座標 (X={com[0]:.1f}, Y高度={com[1]:.2f}, Z={com[2]:.1f}) mm"
            )

    print("\n  [2] 輕量化表面網格檔（.obj，供階段二、三 PyChrono 多體動力學使用）")
    obj_desc = {
        "T142_pad_1_4_scale.obj": "單一履帶膠塊（含倒角，超低面數確保雲端算力流暢）",
        "wheel_end_1_4_scale.obj": "左主動輪／右從動輪（圓柱輪體，半徑 82 mm）",
        "wheel_center_1_4_scale.obj": "中央支撐壓輪（承受 2,500 N 下壓力，半徑 85 mm）",
        "concrete_road_plane.obj": "下方水泥對磨移動路面（90 m 長剛性平板）",
    }
    for fname, desc in obj_desc.items():
        info = files.get(fname)
        if isinstance(info, dict):
            print(f"      - {fname}：{info['vertices']} 個頂點 / {info['triangles']} 個三角面 — {desc}")
    print("=" * 72)


def print_stage2_zh(res: Dict[str, Any]) -> None:
    """Print beginner-friendly Chinese summary of Stage 2 MBD topology & DOF check."""
    print("=" * 72)
    print(" 【階段二執行結果｜白話中文解讀】PyChrono 整機裝配與自由度驗證")
    print("=" * 72)
    print(f"  ● 檢核狀態：{res.get('status')}（PyChrono 版本：{res.get('pychrono_version')}）")
    print(f"  ● 剛體總數：{res.get('n_bodies_total')} 個（其中可動剛體 {res.get('n_bodies_active')} 個：3 輪＋1 壓輪滑座＋33 塊履帶＋1 水泥路面）")
    print(f"  ● 運動接頭總數：{res.get('n_links')} 組（含 32 組履帶旋轉鉸鏈＋1 組球鉸閉合銷，避免過約束鎖死）")
    print(f"  ● 有效機構自由度（DOF）：{res.get('net_physical_dof')}（系統可自由運轉、無鎖死）")
    print(f"  ● 第 0 秒履帶閉合最大誤差：{res.get('max_initial_violation_m', 0.0):.3e} m（要求 < 1e-6 m，愈接近 0 代表閉合愈完美）")
    print("=" * 72)


def print_stage3_zh(res: Dict[str, Any]) -> None:
    """Print beginner-friendly Chinese summary of Stage 3 dynamic solve."""
    print("=" * 72)
    print(" 【階段三執行結果｜白話中文解讀】動態穩態求解與力學邊界萃取")
    print("=" * 72)
    print(f"  ● 求解狀態：{res.get('status')}（實際運算耗時：{res.get('wall_clock_s')} 秒）")
    print(
        f"  ● 垂向載荷平衡檢核：目標 {res.get('target_vertical_load_N'):.0f} N → "
        f"穩態實測總接地反力平均 {res.get('steady_total_normal_mean_N'):.1f} N（誤差 {res.get('load_equilibrium_error_pct'):.2f}%）"
    )
    print(f"  ● 單一膠塊通過壓輪區之峰值正向力 (W_max)：{res.get('w_max_N'):.1f} N（將自動傳入階段四算接觸應力）")
    print(f"  ● 對應之峰值切向摩擦力 (Ft)：{res.get('ft_at_wmax_N'):.1f} N（實測等效摩擦係數 μ ≈ {res.get('effective_mu_measured')}）")
    print(f"  ● 左側主動輪穩態驅動扭矩：{res.get('steady_torque_mean_Nm'):.2f} N·m")
    print(f"  ● 單一膠塊每繞行一圈之相對滑移距離 (L_cycle)：{res.get('slip_per_cycle_mm'):.3f} mm（繞行頻率 {res.get('loop_frequency_Hz')} Hz）")
    print("=" * 72)


def print_stage4_zh(res: Dict[str, Any]) -> None:
    """Print beginner-friendly Chinese summary of Stage 4 CalculiX micro-FEA."""
    print("=" * 72)
    print(" 【階段四執行結果｜白話中文解讀】單一膠塊微觀有限元素應力分析")
    print("=" * 72)
    band = res.get("target_pressure_band_kpa", [200, 300])
    verdict = f"達標（精準落於 {band[0]:.0f}～{band[1]:.0f} kPa 驗收區間內！）" if res.get("pressure_target_passed") else "超出區間，建議檢視輸入正向力或橡膠硬度"
    print(f"  ● 應力驗收結果：{res.get('status')} — {verdict}")
    print(f"  ● 導入邊界載荷：峰值正向力 {res.get('input_w_max_N'):.1f} N，切向摩擦力 {res.get('input_ft_N'):.1f} N")
    print(f"  ● 膠塊底面峰值接觸壓力：{res.get('peak_contact_pressure_kpa'):.1f} kPa（平均壓力 {res.get('mean_contact_pressure_kpa'):.1f} kPa，應力集中倍數 {res.get('pressure_concentration_factor')}×）")
    print(f"  ● 橡膠內部最大等校應力 (Von Mises)：{res.get('peak_rubber_von_mises_kpa'):.1f} kPa")
    print(f"  ● 膠塊受壓最大垂向變形量：{res.get('max_vertical_compression_mm'):.3f} mm")
    ms = res.get("mesh_stats", {})
    print(f"  ● 網格規模：{ms.get('total_nodes')} 節點 / {ms.get('total_c3d10_elements')} 個二階四面體（底面加密尺寸 {ms.get('contact_zone_mean_edge_mm')} mm）")
    print("=" * 72)


def print_stage5_zh(res: Dict[str, Any]) -> None:
    """Print beginner-friendly Chinese summary of Stage 5 wear calibration & life prediction."""
    print("=" * 72)
    print(" 【階段五執行結果｜白話中文解讀】磨耗參數校正與膠塊壽命預測")
    print("=" * 72)
    arch = res.get("archard_base_model", {})
    th = res.get("calibrated_thermal_params", {})
    fit = res.get("calibration_fit", {})
    pred = res.get("prediction", {})
    print(f"  ● 整體檢核狀態：{res.get('status')}（校正資料來源：{res.get('field_data_source')}）")
    print(f"  ● Archard 基礎磨耗係數 k：{arch.get('k_dimensionless')}（依實車等效正向力 {arch.get('W_full_scale_equiv_N')} N 推算）")
    print(f"  ● 熱敏磨耗公式擬合係數：A = {th.get('A')}、指數 P = {th.get('P')}、熱敏係數 B = {th.get('B')} /°C（基準溫度 {th.get('T0_C')}°C）")
    print(f"  ● 25 km 短程擬合精準度：判定係數 R² = {fit.get('r2')}、均方根誤差 RMSE = {fit.get('rmse_g')} g（愈接近 0 愈精準）")
    print(
        f"  ● 預測失效里程（降至 {res.get('failure_weight_threshold_g')} g 門檻）："
        f"{pred.get('predicted_failure_mileage_km')} km（常溫巡航基準 {pred.get('nominal_cruise_temp_C')}°C；"
        f"對標報告基準 {pred.get('reference_failure_mileage_km')} km，偏差 {pred.get('deviation_from_reference_pct'):+.2f}%）"
    )
    print("  ● 不同工作溫度下之預測壽命：")
    for item in res.get("temperature_sensitivity", []):
        print(f"      - 膠塊溫度 {item['temp_C']:4.1f}°C → 預估壽命約 {item['predicted_failure_km']:6.1f} km")
    print("=" * 72)
