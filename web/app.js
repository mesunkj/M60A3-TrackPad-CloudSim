/* M60A3-TrackPad-CloudSim — Interactive Digital Twin Command Room Logic */
(function () {
  "use strict";

  const D = window.SIM_DATA;
  const OUT = D.project.outputsRelPath;

  // =========================================================================
  // 1. Navigation & Pipeline Stepper
  // =========================================================================
  const stepBtns = document.querySelectorAll(".step-btn");
  const panels = document.querySelectorAll(".tab-panel");

  function switchTab(tabId) {
    stepBtns.forEach((b) => b.classList.toggle("active", b.dataset.tab === tabId));
    panels.forEach((p) => p.classList.toggle("active", p.id === tabId));
    window.scrollTo({ top: 0, behavior: "smooth" });
    if (tabId === "tab-stage5") {
      // Ensure canvas sizes crisply when becoming visible
      requestAnimationFrame(renderStage5Canvas);
    }
  }

  stepBtns.forEach((btn) => btn.addEventListener("click", () => switchTab(btn.dataset.tab)));
  document.querySelectorAll("[data-goto]").forEach((el) => {
    el.addEventListener("click", () => switchTab(el.dataset.goto));
  });

  // =========================================================================
  // 2. Fullscreen Image Lightbox
  // =========================================================================
  const lightbox = document.getElementById("lightboxModal");
  const lightboxImg = document.getElementById("lightboxImg");
  const lightboxCap = document.getElementById("lightboxCaption");

  document.querySelectorAll("[data-zoom]").forEach((el) => {
    el.addEventListener("click", () => {
      lightboxImg.src = el.dataset.zoom;
      lightboxCap.textContent = el.dataset.caption || "";
      lightbox.classList.add("open");
    });
  });

  function closeLightbox() {
    lightbox.classList.remove("open");
  }
  document.getElementById("lightboxClose").addEventListener("click", closeLightbox);
  lightbox.addEventListener("click", (e) => {
    if (e.target === lightbox) closeLightbox();
  });
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape") closeLightbox();
  });

  // =========================================================================
  // 3. Stage 1 — Clearance Table, Raw Report & Interactive Pad Simulator
  // =========================================================================
  const s1Table = document.getElementById("s1ClearanceTable");
  s1Table.innerHTML =
    `<thead><tr><th>檢核部位</th><th>最小幾何間隙 (mm)</th><th>安全標準</th><th>狀態</th></tr></thead><tbody>` +
    D.stage1.clearances
      .map(
        (c) => `<tr>
          <td>${c.label}</td>
          <td style="font-family:var(--font-mono); color:#34d399; font-weight:700;">+${c.valueMm.toFixed(4)} mm</td>
          <td style="color:var(--text-secondary);">嚴格 &gt; 0.000 mm（零干涉）</td>
          <td><span class="pill pill-pass">${c.status}</span></td>
        </tr>`
      )
      .join("") +
    `</tbody>`;
  document.getElementById("s1RawReport").textContent = D.stage1.rawReport;

  const s1Len = document.getElementById("s1Len");
  const s1Wid = document.getElementById("s1Wid");
  const s1Ch = document.getElementById("s1Ch");
  const s1Load = document.getElementById("s1Load");

  function updateStage1Sim() {
    const L = parseFloat(s1Len.value);
    const W = parseFloat(s1Wid.value);
    const ch = parseFloat(s1Ch.value);
    const F = parseFloat(s1Load.value);

    document.getElementById("s1LenVal").textContent = `${L.toFixed(1)} mm`;
    document.getElementById("s1WidVal").textContent = `${W.toFixed(1)} mm`;
    document.getElementById("s1ChVal").textContent = `${ch.toFixed(1)} mm`;
    document.getElementById("s1LoadVal").textContent = `${F.toFixed(0)} N`;

    const nomAreaMm2 = L * W;
    const flatL = Math.max(10, L - 2 * ch);
    const flatW = Math.max(20, W - 2 * ch);
    const flatAreaMm2 = flatL * flatW;
    const pressureKpa = (F / flatAreaMm2) * 1000.0;

    document.getElementById("s1AreaOut").textContent = `${(flatAreaMm2 / 100).toFixed(2)} cm²`;
    document.getElementById("s1NomOut").textContent = `名義外框 ${(nomAreaMm2 / 100).toFixed(2)} cm²`;

    const pOut = document.getElementById("s1PressOut");
    const pTag = document.getElementById("s1PressTag");
    const fill = document.getElementById("s1MeterFill");
    pOut.textContent = `${pressureKpa.toFixed(1)} kPa`;

    const inBand = pressureKpa >= 200 && pressureKpa <= 300;
    pOut.className = `kpi-value ${inBand ? "emerald" : "amber"}`;
    pTag.textContent = inBand
      ? "PASS · 精準落於 200～300 kPa 目標內"
      : pressureKpa < 200
      ? "低於 200 kPa（偏保守輕載）"
      : "高於 300 kPa（建議增寬或降載）";
    fill.className = `meter-fill ${inBand ? "" : "warn"}`;
    fill.style.width = `${Math.min(100, (pressureKpa / 500) * 100).toFixed(1)}%`;

    // Draw live cross-section SVG
    const svg = document.getElementById("s1Svg");
    const scale = 4.6;
    const cx = 180;
    const yRoad = 100;
    const yPadBot = yRoad - 4;
    const hRub = 11 * scale;
    const hStl = 5 * scale;
    const halfW = (L / 2) * scale;
    const chPx = ch * scale;

    const rubPts = [
      `${cx - halfW + chPx},${yPadBot}`,
      `${cx + halfW - chPx},${yPadBot}`,
      `${cx + halfW},${yPadBot - chPx}`,
      `${cx + halfW},${yPadBot - hRub}`,
      `${cx - halfW},${yPadBot - hRub}`,
      `${cx - halfW},${yPadBot - chPx}`
    ].join(" ");

    svg.innerHTML = `
      <line x1="20" y1="${yRoad}" x2="340" y2="${yRoad}" stroke="#f59e0b" stroke-width="3" stroke-dasharray="6 4"/>
      <text x="26" y="${yRoad + 14}" fill="#fbbf24" font-size="10" font-family="monospace">Concrete Road (Gap = +0.50 mm)</text>
      <polygon points="${rubPts}" fill="#334155" stroke="#22d3ee" stroke-width="1.6"/>
      <rect x="${cx - halfW}" y="${yPadBot - hRub - hStl}" width="${halfW * 2}" height="${hStl}" fill="#1d4ed8" fill-opacity="0.7" stroke="#60a5fa" stroke-width="1.5"/>
      <text x="${cx}" y="${yPadBot - hRub / 2 + 4}" text-anchor="middle" fill="#e2e8f0" font-size="11" font-weight="700">橡膠本體 11 mm（倒角 ${ch.toFixed(1)} mm）</text>
      <text x="${cx}" y="${yPadBot - hRub - hStl / 2 + 4}" text-anchor="middle" fill="#dbeafe" font-size="10.5" font-weight="700">鋼背板 5 mm</text>
      <text x="${cx}" y="14" text-anchor="middle" fill="#34d399" font-size="11" font-family="monospace">L = ${L.toFixed(1)} mm × W = ${W.toFixed(1)} mm → ${pressureKpa.toFixed(1)} kPa</text>
    `;
  }

  [s1Len, s1Wid, s1Ch, s1Load].forEach((inp) => inp.addEventListener("input", updateStage1Sim));
  document.getElementById("s1ResetBtn").addEventListener("click", () => {
    s1Len.value = 40;
    s1Wid.value = 95;
    s1Ch.value = 2;
    s1Load.value = 833;
    updateStage1Sim();
  });
  updateStage1Sim();

  // =========================================================================
  // 4. Stage 2 — Raw Report & Interactive Constraint Topology Toggle
  // =========================================================================
  document.getElementById("s2RawReport").textContent = D.stage2.rawReport;
  const s2BtnBad = document.getElementById("s2ModeBad");
  const s2BtnGood = document.getElementById("s2ModeGood");
  const s2Svg = document.getElementById("s2Svg");
  const s2Box = document.getElementById("s2ExplainBox");

  function renderStage2Topology(mode) {
    const isGood = mode === "good";
    s2BtnGood.className = `btn-toggle ${isGood ? "active" : ""}`;
    s2BtnBad.className = `btn-toggle ${!isGood ? "active-warn" : ""}`;

    if (isGood) {
      s2Svg.innerHTML = `
        <rect x="20" y="16" width="110" height="36" rx="8" fill="#1e293b" stroke="#94a3b8" stroke-width="1.6"/>
        <text x="75" y="38" text-anchor="middle" fill="#f8fafc" font-size="12" font-weight="700">固定機架 Ground</text>
        <line x1="75" y1="52" x2="75" y2="86" stroke="#22d3ee" stroke-width="2.5"/>
        <text x="84" y="73" fill="#22d3ee" font-size="10.5" font-family="monospace">Prismatic Y (1 DOF)</text>
        <rect x="20" y="86" width="110" height="36" rx="8" fill="rgba(34,211,238,0.18)" stroke="#22d3ee" stroke-width="1.8"/>
        <text x="75" y="108" text-anchor="middle" fill="#e0f2fe" font-size="11.5" font-weight="700">垂直滑座 Carrier</text>
        <line x1="75" y1="122" x2="75" y2="152" stroke="#10b981" stroke-width="2.5"/>
        <text x="84" y="141" fill="#34d399" font-size="10.5" font-family="monospace">Revolute Z (1 DOF)</text>
        <circle cx="75" cy="176" r="24" fill="rgba(16,185,129,0.22)" stroke="#10b981" stroke-width="2"/>
        <text x="75" y="180" text-anchor="middle" fill="#ecfdf5" font-size="11" font-weight="700">中央壓輪</text>

        <rect x="215" y="16" width="185" height="184" rx="12" fill="rgba(16,185,129,0.08)" stroke="#10b981" stroke-width="1.4"/>
        <text x="307" y="42" text-anchor="middle" fill="#34d399" font-size="12.5" font-weight="800">33 塊履帶無過約束閉合</text>
        <text x="307" y="70" text-anchor="middle" fill="#e2e8f0" font-size="11.5">• 32 組 Revolute 旋轉鉸鏈</text>
        <text x="307" y="96" text-anchor="middle" fill="#22d3ee" font-size="11.5" font-weight="700">• 第 33 組改採 Spherical 球鉸</text>
        <text x="307" y="122" text-anchor="middle" fill="#e2e8f0" font-size="11.5">• #0 塊加 Planar Z=0 防側偏</text>
        <text x="307" y="156" text-anchor="middle" fill="#34d399" font-size="13" font-family="monospace" font-weight="800">結果：38 DOF · 誤差 0.000 m</text>
        <text x="307" y="180" text-anchor="middle" fill="#94a3b8" font-size="10.5">2,500 N 垂直壓載＋自由滾動完全解耦</text>
      `;
      s2Box.className = "callout callout-emerald";
      s2Box.innerHTML =
        "<strong>正解（已實作於 stage2_mbd_assembly.py）</strong>：利用中間剛體 <code>center_vertical_carrier</code> 串聯滑動與旋轉，並用球鉸消除 3D 閉合環的冗餘旋轉約束，求解器雅可比矩陣完全良態、零鎖死！";
    } else {
      s2Svg.innerHTML = `
        <rect x="20" y="20" width="120" height="36" rx="8" fill="#1e293b" stroke="#94a3b8" stroke-width="1.6"/>
        <text x="80" y="42" text-anchor="middle" fill="#f8fafc" font-size="12" font-weight="700">固定機架 Ground</text>
        <line x1="55" y1="56" x2="55" y2="140" stroke="#f43f5e" stroke-width="2.5" stroke-dasharray="5 3"/>
        <line x1="105" y1="56" x2="105" y2="140" stroke="#f43f5e" stroke-width="2.5" stroke-dasharray="5 3"/>
        <text x="16" y="102" fill="#fb7185" font-size="10" font-family="monospace">Prismatic</text>
        <text x="112" y="102" fill="#fb7185" font-size="10" font-family="monospace">Revolute</text>
        <circle cx="80" cy="168" r="24" fill="rgba(244,63,94,0.2)" stroke="#f43f5e" stroke-width="2"/>
        <text x="80" y="172" text-anchor="middle" fill="#ffe4e6" font-size="11" font-weight="700">鎖死 0 DOF</text>

        <rect x="215" y="16" width="185" height="184" rx="12" fill="rgba(244,63,94,0.1)" stroke="#f43f5e" stroke-width="1.4"/>
        <text x="307" y="42" text-anchor="middle" fill="#fb7185" font-size="12.5" font-weight="800">直接照字面建模之陷阱</text>
        <text x="307" y="72" text-anchor="middle" fill="#fecdd3" font-size="11.5">1. 同兩剛體並聯 5+5=10 約束</text>
        <text x="307" y="96" text-anchor="middle" fill="#fecdd3" font-size="11.5">→ 中央輪既不能滑也不能轉！</text>
        <text x="307" y="128" text-anchor="middle" fill="#fecdd3" font-size="11.5">2. 33 組全 Revolute 閉合</text>
        <text x="307" y="152" text-anchor="middle" fill="#fecdd3" font-size="11.5">→ 3 條冗餘面外約束導致奇異</text>
        <text x="307" y="182" text-anchor="middle" fill="#fbbf24" font-size="11.5" font-weight="700">結果：動態求解直接發散或卡死</text>
      `;
      s2Box.className = "callout callout-amber";
      s2Box.innerHTML =
        "<strong>為何不能直接照字面並聯？</strong>：在多體動力學中，同一對剛體間並聯 Prismatic（鎖死旋轉）與 Revolute（鎖死平移），交集後會變成 <strong>0 DOF 完全焊死</strong>，必須靠中間滑座串聯解耦。";
    }
  }

  s2BtnBad.addEventListener("click", () => renderStage2Topology("bad"));
  s2BtnGood.addEventListener("click", () => renderStage2Topology("good"));
  renderStage2Topology("good");

  // =========================================================================
  // 5. Stage 3 — Video Slow-Mo Controls & Operating Condition Calculator
  // =========================================================================
  const s3Video = document.getElementById("s3Video");
  const rateBtns = document.querySelectorAll("[data-rate]");
  rateBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      const r = parseFloat(btn.dataset.rate);
      s3Video.playbackRate = r;
      rateBtns.forEach((b) => b.classList.toggle("active", b === btn));
    });
  });

  const s3Spd = document.getElementById("s3Spd");
  const s3Load = document.getElementById("s3Load");
  const s3Slip = document.getElementById("s3Slip");

  function updateStage3Sim() {
    const kmh = parseFloat(s3Spd.value);
    const loadN = parseFloat(s3Load.value);
    const slipPct = parseFloat(s3Slip.value);

    document.getElementById("s3SpdVal").textContent = `${kmh.toFixed(1)} km/hr`;
    document.getElementById("s3LoadVal").textContent = `${loadN.toLocaleString()} N`;
    document.getElementById("s3SlipVal").textContent = `${slipPct.toFixed(1)} %`;

    const vMps = kmh / 3.6;
    const rPitch = 0.088;
    const perim = 1.45767;
    const omega = vMps / rPitch;
    const rpm = (omega * 60) / (2 * Math.PI);
    const hz = vMps / perim;
    const totGroundN = loadN + 142.0;
    const avg3N = loadN / 3.0;
    const singlePeakN = loadN * (1844.76 / 2500.0);
    const blocksPerFrame = (vMps / 30.0) / 0.044;
    const frac = Math.abs(blocksPerFrame - Math.round(blocksPerFrame));
    const estSlipMm = 3.149 * (slipPct / 3.5);

    document.getElementById("s3RpmOut").textContent = `${rpm.toFixed(1)} RPM`;
    document.getElementById("s3HzOut").textContent = `履帶繞行頻率 ${hz.toFixed(2)} Hz`;
    document.getElementById("s3TotOut").textContent = `${totGroundN.toFixed(0)} N`;
    document.getElementById("s3SingleOut").textContent = `3 塊均分 ≈ ${avg3N.toFixed(0)} N / 單輪集中 ≈ ${singlePeakN.toFixed(0)} N`;
    document.getElementById("s3AliasOut").textContent = `${blocksPerFrame.toFixed(2)} 塊/幀`;
    document.getElementById("s3AliasNote").textContent =
      frac < 0.14 ? "極接近整數 → 明顯車輪慢動作錯覺" : "偏離整數 → 視覺跳動較快";
    document.getElementById("s3SlipOut").textContent = `${estSlipMm.toFixed(2)} mm`;
  }

  [s3Spd, s3Load, s3Slip].forEach((inp) => inp.addEventListener("input", updateStage3Sim));
  document.getElementById("s3ResetBtn").addEventListener("click", () => {
    s3Spd.value = 24;
    s3Load.value = 2500;
    s3Slip.value = 3.5;
    updateStage3Sim();
  });
  updateStage3Sim();

  // =========================================================================
  // 6. Stage 4 — Before vs After Upgrade Switcher
  // =========================================================================
  const s4BtnBefore = document.getElementById("s4BtnBefore");
  const s4BtnAfter = document.getElementById("s4BtnAfter");

  function renderStage4Mode(mode) {
    const isAfter = mode === "after";
    const info = isAfter ? D.stage4.afterUpgrade : D.stage4.beforeUpgrade;

    s4BtnAfter.className = `btn-toggle ${isAfter ? "active" : ""}`;
    s4BtnBefore.className = `btn-toggle ${!isAfter ? "active-warn" : ""}`;

    const badge = document.getElementById("s4BannerBadge");
    badge.className = `pill ${isAfter ? "pill-pass" : "pill-warn"}`;
    badge.textContent = isAfter
      ? `實測狀態：PASS · 平均接觸壓力 ${info.mean_contact_pressure_kpa.toFixed(1)} kPa`
      : `升級前對照：WARN · 峰值偏磨 ${info.peak_contact_pressure_kpa.toFixed(1)} kPa`;

    document.getElementById("s4LoadKpi").textContent = `${info.input_w_max_N.toFixed(0)} N / ${info.input_ft_N.toFixed(1)} N`;
    document.getElementById("s4TimeKpi").textContent = `CalculiX 求解耗時 ${info.wall_clock_s.toFixed(1)} 秒`;

    const meanEl = document.getElementById("s4MeanKpi");
    meanEl.textContent = `${info.mean_contact_pressure_kpa.toFixed(1)} kPa`;
    meanEl.className = `kpi-value ${isAfter ? "emerald" : "amber"}`;
    document.getElementById("s4StatusKpi").textContent = isAfter
      ? "PASS · 精準命中 200～300 kPa 驗收帶"
      : "WARN · 有效面積縮小致均壓偏高";

    const peakEl = document.getElementById("s4PeakKpi");
    peakEl.textContent = `${info.peak_contact_pressure_kpa.toFixed(1)} kPa (${info.pressure_concentration_factor.toFixed(2)}×)`;
    peakEl.className = `kpi-value ${isAfter ? "cyan" : "rose"}`;
    document.getElementById("s4VmKpi").textContent = `橡膠 Von Mises：${info.peak_rubber_von_mises_kpa.toFixed(1)} kPa`;

    const deflEl = document.getElementById("s4DeflKpi");
    deflEl.textContent = `${info.max_vertical_compression_mm.toFixed(3)} mm`;
    deflEl.className = `kpi-value ${isAfter ? "emerald" : "amber"}`;

    const fill = document.getElementById("s4GaugeFill");
    fill.className = `meter-fill ${isAfter ? "" : "warn"}`;
    fill.style.width = `${Math.min(100, (info.mean_contact_pressure_kpa / 1000) * 100).toFixed(1)}%`;

    const diag = document.getElementById("s4DiagBox");
    diag.className = `callout ${isAfter ? "callout-emerald" : "callout-amber"}`;
    diag.innerHTML = `<strong>${info.label}</strong><br/>${info.diagnosis}`;
  }

  s4BtnBefore.addEventListener("click", () => renderStage4Mode("before"));
  s4BtnAfter.addEventListener("click", () => renderStage4Mode("after"));
  renderStage4Mode("after");

  // =========================================================================
  // 7. Stage 5 — Live Thermal-Wear Life Simulator (Canvas + Browser Re-Fit)
  // =========================================================================
  let activeParams = {
    A: D.stage5.calibrated_thermal_params.A,
    P: D.stage5.calibrated_thermal_params.P,
    B: D.stage5.calibrated_thermal_params.B,
    T0: D.stage5.calibrated_thermal_params.T0_C,
    r2: D.stage5.calibration_fit.r2,
    rmse: D.stage5.calibration_fit.rmse_g
  };

  let checkpoints = D.stage5.calibration_fit.checkpoints.map((c) => ({ ...c }));

  const s5Temp = document.getElementById("s5Temp");
  const s5Thresh = document.getElementById("s5Thresh");
  const s5Mech = document.getElementById("s5Mech");
  const s5Canvas = document.getElementById("s5Canvas");
  const s5Body = document.getElementById("s5CheckpointBody");

  function massLoss(xKm, tempC, mechScale, p) {
    if (xKm <= 0) return 0;
    return p.A * Math.pow(xKm * mechScale, p.P) * Math.exp(p.B * (tempC - p.T0));
  }

  function solveLifeKm(dmLimit, tempC, mechScale, p) {
    const denom = p.A * Math.exp(p.B * (tempC - p.T0));
    if (denom <= 0 || p.P <= 0 || dmLimit <= 0) return NaN;
    return Math.pow(dmLimit / denom, 1.0 / p.P) / mechScale;
  }

  function renderCheckpointTable() {
    const m0 = checkpoints[0].weight_g;
    s5Body.innerHTML = checkpoints
      .map(
        (row, idx) => `<tr>
          <td style="font-family:var(--font-mono); font-weight:700; color:var(--cyan);">${row.km.toFixed(0)} km</td>
          <td><input type="number" step="0.1" class="cell-input" data-field="weight_g" data-idx="${idx}" value="${row.weight_g.toFixed(1)}" /></td>
          <td><input type="number" step="0.1" class="cell-input" data-field="temp_C" data-idx="${idx}" value="${row.temp_C.toFixed(1)}" /></td>
          <td style="font-family:var(--font-mono); color:#fbbf24;">-${Math.max(0, m0 - row.weight_g).toFixed(1)} g</td>
        </tr>`
      )
      .join("");

    s5Body.querySelectorAll("input.cell-input").forEach((inp) => {
      inp.addEventListener("change", () => {
        const i = parseInt(inp.dataset.idx, 10);
        const f = inp.dataset.field;
        const v = parseFloat(inp.value);
        if (!Number.isNaN(v)) {
          checkpoints[i][f] = v;
          renderCheckpointTable();
          renderStage5Canvas();
        }
      });
    });
  }

  // Lightweight in-browser nonlinear least-squares coordinate/pattern search refitter
  function refitFromCheckpoints() {
    const m0 = checkpoints[0].weight_g;
    const pts = checkpoints.slice(1).filter((c) => c.km > 0 && m0 - c.weight_g > 0);
    if (pts.length < 3) {
      document.getElementById("s5FitMsg").textContent = "至少需要 3 筆大於 0 km 且重量遞減的數據點才能擬合。";
      return;
    }

    const T0 = activeParams.T0;
    function sse(A, P, B) {
      let s = 0;
      for (const pt of pts) {
        const pred = A * Math.pow(pt.km, P) * Math.exp(B * (pt.temp_C - T0));
        const err = pred - (m0 - pt.weight_g);
        s += err * err;
      }
      return s;
    }

    let bestA = activeParams.A;
    let bestP = activeParams.P;
    let bestB = activeParams.B;
    let bestErr = sse(bestA, bestP, bestB);

    // Multi-scale pattern search (converges in < 3 ms in browser)
    let stepA = 0.5, stepP = 0.08, stepB = 0.004;
    for (let iter = 0; iter < 180; iter++) {
      let improved = false;
      const candidates = [
        [bestA + stepA, bestP, bestB],
        [bestA - stepA, bestP, bestB],
        [bestA, bestP + stepP, bestB],
        [bestA, bestP - stepP, bestB],
        [bestA, bestP, bestB + stepB],
        [bestA, bestP, bestB - stepB]
      ];
      for (const [cA, cP, cB] of candidates) {
        if (cA < 0.1 || cA > 40 || cP < 0.5 || cP > 1.5 || cB < 0.001 || cB > 0.06) continue;
        const e = sse(cA, cP, cB);
        if (e < bestErr) {
          bestErr = e;
          bestA = cA;
          bestP = cP;
          bestB = cB;
          improved = true;
        }
      }
      if (!improved) {
        stepA *= 0.65;
        stepP *= 0.65;
        stepB *= 0.65;
      }
    }

    const obsDm = checkpoints.map((c) => m0 - c.weight_g);
    const meanDm = obsDm.reduce((a, b) => a + b, 0) / obsDm.length;
    const ssTot = obsDm.reduce((acc, v) => acc + (v - meanDm) ** 2, 0);
    const r2 = 1 - bestErr / Math.max(1e-9, ssTot);
    const rmse = Math.sqrt(bestErr / checkpoints.length);

    activeParams = { A: bestA, P: bestP, B: bestB, T0, r2, rmse };
    document.getElementById("s5FitMsg").innerHTML =
      `<strong>即時重新擬合完成！</strong> 新參數：A=${bestA.toFixed(3)}, P=${bestP.toFixed(3)}, B=${bestB.toFixed(5)} /°C ｜ R² = <strong>${r2.toFixed(5)}</strong> ｜ RMSE = <strong>${rmse.toFixed(2)} g</strong>`;
    renderStage5Canvas();
  }

  function renderStage5Canvas() {
    const tempC = parseFloat(s5Temp.value);
    const threshG = parseFloat(s5Thresh.value);
    const mech = parseFloat(s5Mech.value);
    const m0 = checkpoints[0].weight_g;
    const dmLimit = Math.max(20, m0 - threshG);

    document.getElementById("s5TempVal").textContent = `${tempC.toFixed(1)} °C`;
    document.getElementById("s5ThreshVal").textContent = `${threshG.toFixed(1)} g`;
    document.getElementById("s5MechVal").textContent = `${mech.toFixed(2)} ×`;

    const lifeKm = solveLifeKm(dmLimit, tempC, mech, activeParams);
    const refKm = D.stage5.prediction.reference_failure_mileage_km;
    const devPct = ((lifeKm - refKm) / refKm) * 100;

    document.getElementById("s5LifeOut").textContent = `${lifeKm.toFixed(1)} km`;
    document.getElementById("s5DevOut").textContent = `對標報告基準 ${refKm.toFixed(1)} km · 偏差 ${devPct >= 0 ? "+" : ""}${devPct.toFixed(2)}%`;

    document.getElementById("s5ParamsReadout").innerHTML = `
      <div>公式：Δm = A · Xₙ<sup>P</sup> · exp(B·(T − ${activeParams.T0}°C))</div>
      <div>A = <span style="color:#22d3ee">${activeParams.A.toFixed(4)}</span> ｜ P = <span style="color:#22d3ee">${activeParams.P.toFixed(4)}</span> ｜ B = <span style="color:#22d3ee">${activeParams.B.toFixed(5)}</span> /°C</div>
      <div>Archard k = <span style="color:#34d399">${D.stage5.archard_base_model.k_dimensionless.toExponential(3)}</span> ｜ R² = <span style="color:#34d399">${activeParams.r2.toFixed(5)}</span></div>
      <div>低溫 18.6°C：<strong>${solveLifeKm(dmLimit, 18.6, mech, activeParams).toFixed(1)} km</strong> ｜ 高溫 41.7°C：<strong>${solveLifeKm(dmLimit, 41.7, mech, activeParams).toFixed(1)} km</strong></div>
    `;

    // Crisp HiDPI Canvas drawing
    const dpr = window.devicePixelRatio || 1;
    const rect = s5Canvas.getBoundingClientRect();
    const cssW = Math.max(480, rect.width || 760);
    const cssH = 360;
    s5Canvas.width = Math.round(cssW * dpr);
    s5Canvas.height = Math.round(cssH * dpr);

    const ctx = s5Canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, cssW, cssH);

    const pad = { l: 64, r: 28, t: 28, b: 46 };
    const pw = cssW - pad.l - pad.r;
    const ph = cssH - pad.t - pad.b;

    const xMax = Math.max(320, Math.ceil((lifeKm * 1.2) / 50) * 50);
    const yMin = Math.min(threshG - 110, 1450);
    const yMax = m0 + 40;

    const toX = (x) => pad.l + (x / xMax) * pw;
    const toY = (y) => pad.t + ((yMax - y) / (yMax - yMin)) * ph;

    // Grid lines
    ctx.strokeStyle = "rgba(148, 163, 184, 0.14)";
    ctx.lineWidth = 1;
    ctx.font = "11px Consolas, monospace";
    ctx.fillStyle = "#94a3b8";

    for (let x = 0; x <= xMax; x += 50) {
      const gx = toX(x);
      ctx.beginPath();
      ctx.moveTo(gx, pad.t);
      ctx.lineTo(gx, pad.t + ph);
      ctx.stroke();
      ctx.textAlign = "center";
      ctx.fillText(`${x}`, gx, pad.t + ph + 18);
    }
    for (let y = Math.ceil(yMin / 100) * 100; y <= yMax; y += 100) {
      const gy = toY(y);
      ctx.beginPath();
      ctx.moveTo(pad.l, gy);
      ctx.lineTo(pad.l + pw, gy);
      ctx.stroke();
      ctx.textAlign = "right";
      ctx.fillText(`${y}`, pad.l - 8, gy + 4);
    }

    // Axis titles
    ctx.fillStyle = "#cbd5e1";
    ctx.font = "12px 'Noto Sans TC', sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("累積行駛里程 (km)", pad.l + pw / 2, cssH - 8);
    ctx.save();
    ctx.translate(16, pad.t + ph / 2);
    ctx.rotate(-Math.PI / 2);
    ctx.fillText("單塊膠塊重量 (g)", 0, 0);
    ctx.restore();

    // Thermal envelope polygon (18.6°C to 41.7°C)
    const steps = 120;
    ctx.beginPath();
    for (let i = 0; i <= steps; i++) {
      const x = (xMax * i) / steps;
      const yCold = m0 - massLoss(x, 18.6, mech, activeParams);
      if (i === 0) ctx.moveTo(toX(x), toY(yCold));
      else ctx.lineTo(toX(x), toY(yCold));
    }
    for (let i = steps; i >= 0; i--) {
      const x = (xMax * i) / steps;
      const yHot = m0 - massLoss(x, 41.7, mech, activeParams);
      ctx.lineTo(toX(x), toY(yHot));
    }
    ctx.closePath();
    ctx.fillStyle = "rgba(245, 158, 11, 0.14)";
    ctx.fill();

    // Cold (18.6°C) & Hot (41.7°C) dashed boundaries
    function drawCurve(tVal, color, width, dash) {
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.setLineDash(dash);
      ctx.beginPath();
      for (let i = 0; i <= steps; i++) {
        const x = (xMax * i) / steps;
        const y = m0 - massLoss(x, tVal, mech, activeParams);
        const cx = toX(x), cy = toY(y);
        if (i === 0) ctx.moveTo(cx, cy);
        else ctx.lineTo(cx, cy);
      }
      ctx.stroke();
      ctx.restore();
    }

    drawCurve(18.6, "#38bdf8", 1.5, [5, 4]);
    drawCurve(41.7, "#c084fc", 1.5, [3, 4]);
    // Active selected temperature main curve
    drawCurve(tempC, "#22d3ee", 3.0, []);

    // Failure threshold horizontal dashed line
    const yFail = toY(threshG);
    ctx.save();
    ctx.strokeStyle = "#f43f5e";
    ctx.lineWidth = 2;
    ctx.setLineDash([7, 5]);
    ctx.beginPath();
    ctx.moveTo(pad.l, yFail);
    ctx.lineTo(pad.l + pw, yFail);
    ctx.stroke();
    ctx.restore();

    ctx.fillStyle = "#fb7185";
    ctx.font = "bold 11.5px Consolas, monospace";
    ctx.textAlign = "left";
    ctx.fillText(`失效門檻 ${threshG.toFixed(1)} g`, pad.l + 8, yFail - 7);

    // 25 km checkpoints scatter
    for (const pt of checkpoints) {
      ctx.beginPath();
      ctx.arc(toX(pt.km), toY(pt.weight_g), 4.5, 0, Math.PI * 2);
      ctx.fillStyle = "#10b981";
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.4;
      ctx.stroke();
    }

    // Glowing intersection marker at predicted failure mileage
    if (lifeKm > 0 && lifeKm <= xMax) {
      const ix = toX(lifeKm);
      ctx.save();
      ctx.strokeStyle = "rgba(244, 63, 94, 0.55)";
      ctx.setLineDash([3, 4]);
      ctx.beginPath();
      ctx.moveTo(ix, pad.t);
      ctx.lineTo(ix, pad.t + ph);
      ctx.stroke();
      ctx.restore();

      ctx.beginPath();
      ctx.arc(ix, yFail, 11, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(245, 158, 11, 0.28)";
      ctx.fill();

      ctx.beginPath();
      ctx.arc(ix, yFail, 5.5, 0, Math.PI * 2);
      ctx.fillStyle = "#fbbf24";
      ctx.fill();
      ctx.strokeStyle = "#fff";
      ctx.lineWidth = 1.8;
      ctx.stroke();

      // Floating callout pill
      const boxW = 166, boxH = 42;
      const bx = Math.min(pad.l + pw - boxW - 6, Math.max(pad.l + 8, ix - boxW / 2));
      const by = Math.max(pad.t + 8, yFail - 58);
      ctx.fillStyle = "rgba(15, 23, 42, 0.94)";
      ctx.strokeStyle = "#fbbf24";
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.roundRect(bx, by, boxW, boxH, 8);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = "#fde68a";
      ctx.font = "bold 12px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.fillText(`預測壽命：${lifeKm.toFixed(1)} km`, bx + boxW / 2, by + 17);
      ctx.fillStyle = "#cbd5e1";
      ctx.font = "11px Consolas, monospace";
      ctx.fillText(`@ T = ${tempC.toFixed(1)}°C (基準 231 km)`, bx + boxW / 2, by + 33);
    }
  }

  [s5Temp, s5Thresh, s5Mech].forEach((inp) => inp.addEventListener("input", renderStage5Canvas));
  document.getElementById("s5RefitBtn").addEventListener("click", refitFromCheckpoints);
  document.getElementById("s5ResetBtn").addEventListener("click", () => {
    s5Temp.value = 38.0;
    s5Thresh.value = 1634.4;
    s5Mech.value = 1.0;
    activeParams = {
      A: D.stage5.calibrated_thermal_params.A,
      P: D.stage5.calibrated_thermal_params.P,
      B: D.stage5.calibrated_thermal_params.B,
      T0: D.stage5.calibrated_thermal_params.T0_C,
      r2: D.stage5.calibration_fit.r2,
      rmse: D.stage5.calibration_fit.rmse_g
    };
    checkpoints = D.stage5.calibration_fit.checkpoints.map((c) => ({ ...c }));
    renderCheckpointTable();
    document.getElementById("s5FitMsg").textContent = "已還原為 Colab 實測校正基準係數。";
    renderStage5Canvas();
  });

  renderCheckpointTable();
  window.addEventListener("resize", () => {
    if (document.getElementById("tab-stage5").classList.contains("active")) {
      renderStage5Canvas();
    }
  });

  // =========================================================================
  // 8. Summary Deliverables Table
  // =========================================================================
  const delivTable = document.getElementById("summaryDeliverables");
  delivTable.innerHTML =
    `<thead><tr><th>階段</th><th>檔名（點擊開啟）</th><th>大小</th><th>用途說明</th></tr></thead><tbody>` +
    D.deliverables
      .map(
        (item) => `<tr>
          <td style="white-space:nowrap; color:var(--cyan); font-weight:700;">${item.stage}</td>
          <td style="font-family:var(--font-mono); font-size:12px;">
            <a href="${OUT}/${item.file}" target="_blank" style="color:#38bdf8; text-decoration:none;">${item.file}</a>
          </td>
          <td style="white-space:nowrap; font-family:var(--font-mono); color:#94a3b8;">${item.size}</td>
          <td style="color:#cbd5e1;">${item.desc}</td>
        </tr>`
      )
      .join("") +
    `</tbody>`;
})();
