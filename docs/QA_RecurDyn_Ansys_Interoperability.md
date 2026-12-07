# 常見工程問答（Q&A）｜RecurDyn／Ansys 精確模型互通性與 Colab CPU／GPU 設定指南

**專案名稱**：`M60A3-TrackPad-CloudSim`（M60A3 履帶膠塊路試測試台雲端協同模擬系統）  
**檔案用途**：紀錄商業軟體（RecurDyn／Ansys／SolidWorks）與本開源雲端系統（PyChrono／Gmsh／CalculiX）之間的模型互通規範、混搭接軌介面，以及 Google Colab 硬體加速器（CPU vs. GPU）選用建議。

---

## Q1：在 RecurDyn 與 Ansys 建立並跑通的精確模型，可以直接放到本系統執行嗎？MBD 建模是否相通？

### 一句話結論
- **物理建模邏輯、力學參數、標準 3D 幾何檔（`.step`）與力學數據（`.csv`）全部 100% 相通**。
- **RecurDyn 專案檔（`.rdyn`）與 Ansys 專案檔（`.wbpj`）本身無法直接丟進 PyChrono／CalculiX 一鍵執行**（不同軟體的專有封閉格式），需透過「標準幾何匯出 ＋ 參數對照」或「階段介面抽換」來銜接。

### 互通性與轉換對照表

| 項目 | 能否直接沿用 | 實務接軌做法與注意事項 |
| :--- | :---: | :--- |
| **1. 單一膠塊精確 3D CAD（`.step`）** | **可直接沿用** | 從 SolidWorks／RecurDyn／Ansys 匯出去特徵後的單塊膠塊 `.step`（單位 `mm`、橡膠底面貼齊 `Y = 0`），放入 `custom_cad/T142_pad_1_4_scale.step` 並於階段一指定 `CUSTOM_CAD_DIR`，**階段四（Gmsh + CalculiX）即可直接切網格並求解**。 |
| **2. MBD 物理與機構參數**（輪徑、座標、33 塊節距、質量、質心、轉動慣量、2,500 N、轉速、摩擦係數） | **100% 相通**（填入設定檔） | RecurDyn 與 PyChrono 的多體動力學拓撲（剛體、Revolute 旋轉副、Prismatic 滑動副、Planar 平面副、Speed Motor）完全一致。將精確模型量測出的實際質量、轉動慣量與尺寸更新至 `config/rig_params.json` 即可對齊。 |
| **3. RecurDyn 專案檔（`.rdyn`／TrackLM）** | **無法直接匯入** | `.rdyn` 為商業專有格式；且 RecurDyn 常用 Hertzian Impact 接觸模型，與 PyChrono SMC 懲罰法之剛度 $K$／阻尼 $C$ 參數定義不同，接觸係數不可直接照抄，需依步長（`dt = 2e-4 s`）重新校準。 |
| **4. 高面數精確零件直接做整機 MBD 碰撞** | **不建議直接跑** | 免費 Colab 僅有 2 vCPU，若將數十萬面齒輪／倒角網格直接用於 33 塊履帶即時 Mesh-Mesh 碰撞會極慢或發散。最佳實踐為「**保留精確質量與轉動慣量 ＋ 使用簡化解析碰撞外殼**」。 |

### 兩種推薦的「商軟 × 雲端開源」協同模式

1. **黃金基準對標模式（Benchmarking）**  
   以 RecurDyn + Ansys 精確模型作為基準真相（Ground Truth），比對本系統階段三輸出之峰值正向力 $W_{\max}$、滑移距離 $L$ 與階段四輸出之接觸壓力（200～300 kPa）；誤差收斂於 `< 5%～10%` 後，日常參數掃描與跨帳號教學／協作即可全由免費 Colab 承擔，免佔用商業授權與工作站。
2. **跨軟體階段混搭模式（Hybrid Pipeline）**  
   若已在 RecurDyn 完成高保真整機 MBD，可直接將 RecurDyn 匯出之時間序列受力與滑移整理為本系統的 `06_dynamic_forces_slip.csv` 與 `06_dynamic_boundary_summary.json` 格式，**直接跳過階段二與階段三，無縫餵入階段四（CalculiX）與階段五（磨耗與壽命外推）**繼續執行。

---

## Q2：完成階段一後，執行階段二～階段五是否需要開啟 Google Colab 的 GPU？

### 結論：**全部 5 個階段都不需要開啟 GPU！請全程維持免費版預設的「CPU」執行階段即可。**

| 執行階段 | 核心運算工具 | 是否需要 GPU？ | 原因說明 |
| :--- | :--- | :---: | :--- |
| **階段一** | Gmsh OCC（參數化 CAD + 零干涉） | **否（純 CPU）** | B-Rep 幾何運算與解析間隙計算皆為 CPU 執行。 |
| **階段二** | PyChrono 裝配與靜態 DOF 驗證 | **否（純 CPU）** | 剛體系統建置與約束矩陣驗算為純 CPU 計算。 |
| **階段三** | PyChrono SMC 動態求解 + FFmpeg 影片 | **否（純 CPU）** | 33 塊剛體閉合鏈與 Bullet SMC 求解器為 CPU 計算（未使用 CUDA 顆粒引擎）；Matplotlib + `libx264` 亦走 CPU。 |
| **階段四** | Gmsh 切網格 + CalculiX (`ccx`) + PyVista | **否（純 CPU）** | `ccx` 稀疏矩陣求解器使用 CPU；PyVista 透過 `Xvfb` 虛擬框架緩衝區做離屏軟體渲染，不依賴實體 GPU。 |
| **階段五** | SciPy 最小平方法校正 + Matplotlib 繪圖 | **否（純 CPU）** | 非線性回歸與繪圖僅耗時約 30 秒，純 CPU 即足夠。 |

> **免費版 Colab 維持 CPU 的額外好處**：不消耗每日有限的免費 GPU 配額、環境連線速度更快，且較不易因 GPU 資源緊張而遭到強制回收或限流斷線。
