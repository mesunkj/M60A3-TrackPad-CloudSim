# M60A3-TrackPad-CloudSim｜M60A3 履帶膠塊路試測試台雲端協同模擬系統

> **英文全名**：`M60A3-TrackPad-CloudSim` — *M60A3 Track Pad Road-Test Rig Cloud Co-Simulation Suite*  
> **中文全名**：M60A3 履帶膠塊路試測試台雲端協同模擬系統（簡稱：M60A3 履帶膠塊磨耗雲端模擬平台）  
> **執行環境**：專為 **Google Colab 免費版（2 vCPU / 12 GB RAM）** 設計之五階段模組化雲端協同分析流水線

---

## 一、 系統架構與五階段執行流程

為克服免費版 Colab 算力限制與 `condacolab` 重啟機制，本專案將「宏觀多體動力學（PyChrono）→ 微觀非線性有限元素（Gmsh + CalculiX）→ 磨耗熱敏壽命外推（SciPy）」拆分為 **5 支獨立可單獨執行的 Google Colab Notebook**，每一步皆透過 Google Drive 持久化中間檔，並立即輸出視覺化圖表／影片／定量報表（**有圖有真相**）：

```text
[Stage 1: 01_Stage1_Env_and_CAD.ipynb]        Gmsh OCC 參數化 1/4 縮尺 CAD + 零干涉驗證
                    │  輸出: 01_simplified_cad/*.step & *.obj, 02_interference_check.txt, 預覽圖
                    ▼
[Stage 2: 02_Stage2_MBD_Assembly_Static.ipynb] PyChrono 三輪+33塊履帶裝配 + 靜態 DOF 驗算
                    │  輸出: 03_topology_dof_report.txt, 04_initial_assembly_2D.png, 05_initial_model_snapshot.obj
                    ▼
[Stage 3: 03_Stage3_MBD_Dynamic_Solver.ipynb]  PyChrono SMC 5秒穩態求解 + 邊界力萃取 + 動畫
                    │  輸出: 06_dynamic_forces_slip.csv, 07_force_torque_curves.png, 08_rig_motion_preview.mp4
                    ▼
[Stage 4: 04_Stage4_Micro_FEA_CalculiX.ipynb]  Gmsh C3D10 局部加密 + CalculiX Mooney-Rivlin 接觸 FEA
                    │  輸出: 09_pad_mesh_check.png, 10_contact_pressure_contour.png (200-300 kPa), 11_pad_deformation.vtk
                    ▼
[Stage 5: 05_Stage5_Wear_Calibration_LifePred.ipynb] Archard + 熱敏公式最小平方校正與 1,634.4 g 壽命外推
                       輸出: 12_calibrated_wear_params.json, 13_weight_decay_prediction.png
```

---

## 二、 專案目錄結構

```text
M60A3-TrackPad-CloudSim_履帶膠塊磨耗雲端模擬/
├── README.md                                        # 本專案總覽與操作手冊
├── config/
│   └── rig_params.json                              # 全專案單一物理與幾何參數基準檔
├── data/
│   └── field_test_25km_baseline.csv                 # 25 km（每 5 km）短程校正基準檔（可替換為真實實測表）
├── docs/
│   ├── FEASIBILITY_AUDIT.md                         # 7 項規格書可行性審查與工程修正說明
│   ├── QA_RecurDyn_Ansys_Interoperability.md        # 常見工程 Q&A：RecurDyn/Ansys 互通與 CPU/GPU 指南
│   └── M60A3_履帶膠塊路試測試台_原規格書.md          # 原始執行規劃書備份
├── src/                                             # 完整無留白之五階段核心計算引擎
│   ├── __init__.py
│   ├── utils.py                                     # Colab/Drive 掛載、前置檢核、中文字型設定
│   ├── track_geometry.py                            # 33 塊履帶精確閉合弦長解析與零干涉計算器
│   ├── stage1_cad_prep.py                           # 階段一：Gmsh OCC 參數化 CAD (.step/.obj) 與檢核
│   ├── stage2_mbd_assembly.py                       # 階段二：PyChrono 8/9 相容建模與 DOF 稽核
│   ├── stage3_mbd_dynamic.py                        # 階段三：PyChrono SMC 穩態求解與 FFmpeg 動畫
│   ├── stage4_micro_fea.py                          # 階段四：Gmsh C3D10 + CalculiX 求解 + 原生 FRD->VTK
│   └── stage5_wear_life.py                          # 階段五：Archard + 熱敏校正與壽命外推
└── notebooks/                                       # 五支免費版 Google Colab 逐步執行筆記本
    ├── 01_Stage1_Env_and_CAD.ipynb
    ├── 02_Stage2_MBD_Assembly_Static.ipynb
    ├── 03_Stage3_MBD_Dynamic_Solver.ipynb
    ├── 04_Stage4_Micro_FEA_CalculiX.ipynb
    └── 05_Stage5_Wear_Calibration_LifePred.ipynb
└── web/                                             # 離線互動式深色數位分身戰情室（免伺服器雙擊開啟）
    ├── index.html                                   # 主入口（直接用瀏覽器雙擊開啟）
    ├── styles.css                                   # 深色戰情室樣式
    ├── app.js                                       # 五階段互動模擬器與即時 Canvas 壽命曲線
    ├── data/sim_data.js                             # 實測驗收數據快照
    └── sync_outputs.ps1                             # 一鍵同步最新 Colab outputs 腳本
```

---

## 三、 Google Colab 免費版快速啟動步驟

1. **上傳或共用專案至 Google Drive（只需一次，完全相容跨帳號集中管理＋捷徑！）**：
   - 可將 `M60A3-TrackPad-CloudSim_履帶膠塊磨耗雲端模擬` 保留原中英文名（或改為短名 `M60A3-TrackPad-CloudSim`）放置於主帳號 Google Drive 並**分享給其他執行帳號**。
   - 其他執行帳號只需在「與我共用」點選「**將捷徑新增至雲端硬碟 → 我的雲端硬碟**」，5 支 Notebook 皆會自動偵測捷徑並解析 `.shortcut-targets-by-id/...` 真實路徑：
     - 若為**編輯者（Editor）**權限：所有 5 階段產出會集中寫回共用目錄之 `outputs/`。
     - 若為**檢視者（Viewer / 唯讀）**權限：`setup_workspace()` 會自動偵測唯讀並將輸出切換至該執行帳號個人雲端硬碟 `/content/drive/MyDrive/M60A3-TrackPad-CloudSim_outputs`，不報錯且跨階段完全串接！
2. **依序開啟並執行 5 支 Notebook**：
   在 Google Drive 內點右鍵 →「選擇開啟工具 → Google Colaboratory」，依序執行 `01` → `02` → `03` → `04` → `05`：
   - **Stage 1（約 1 分鐘）**：檢視 `02_interference_check.txt` 與 4 視圖 CAD 驗證圖。
   - **Stage 2（約 2～3 分鐘）**：執行 Step 2.1 安裝 `condacolab` 後待核心自動重啟，再從 Step 2.2 跑完，檢視 DOF 報告與第 0 秒裝配圖。
   - **Stage 3（約 3～5 分鐘）**：輸出 `06_dynamic_forces_slip.csv`、穩態曲線圖，並於 Colab 內直接播放 5 秒 MP4 動態影片。
   - **Stage 4（約 1～2 分鐘，無須 condacolab）**：輸出 Gmsh 網格圖、CalculiX 接觸壓力彩色雲圖（自動檢核是否落於 200～300 kPa）與 `.vtk` 3D 變形檔。
   - **Stage 5（約 30 秒）**：輸出校正係數 `.json` 與重量衰退外推圖（標註 1,634.4 g 失效門檻與 18.6°C～41.7°C 溫度敏感度帶）。
3. **替換為您的真實 25 km 路試數據**：
   只需用您的實體測試台或實車每 5 km 量測值更新 `data/field_test_25km_baseline.csv`，重新執行 `05_Stage5_Wear_Calibration_LifePred.ipynb` 即可在 30 秒內產出正式實測校正報告。

---

## 四、 檢核項目與可行性詳解

請參閱 [docs/FEASIBILITY_AUDIT.md](docs/FEASIBILITY_AUDIT.md)，內含針對原規劃書 7 項不可直接執行／數值風險點的完整診斷與對應工程解方。
