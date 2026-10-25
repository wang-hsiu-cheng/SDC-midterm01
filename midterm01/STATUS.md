# STATUS — SDC 2026 Midterm01 Localization

> 最後更新：2026-10-25（IMU＋不鎖死 EKF 第一版，worktree `imu-ekf` / branch `worktree-imu-ekf`，尚未 commit）。每次工作結束時更新本檔（任務勾選、實驗紀錄、待決問題）。

## 1. 截止與計分

| 項目 | 時間 |
|---|---|
| Kaggle 截止＋選定最終提交、寄出簡報 | **2026-10-29 09:00** |
| 課堂簡報（4–6 分鐘） | 2026-10-29 |
| E3 zip（程式＋報告＋result_1/2/3.csv＋README） | 2026-11-05 23:59 |

| Track | 幀數 | 權重 r | Baseline | GNSS | 備註 |
|---|---|---|---|---|---|
| Track1 | 3011 | 0.3 | 待確認（Kaggle） | 有 | 另有 3cameras_ply |
| Track2 | 3299 | 0.3 | 待確認（Kaggle） | 有 | map 含 tl/th 欄位，不使用 |
| Track3 | 3142 | 0.4 | private 1.40 | **無** | public 只評前 5–40% |

排名分數：第 1 名 56r、第 2 名 52r、第 3 名 48r、前 50% 42r、前 75% 36r、其餘高於 baseline 30r、低於 baseline 0 分。Kaggle 每日上限 15 次提交。
評分公式：`E = RMSE(Δp[m]) + 0.2 · RMSE(Δθ[deg])`。

## 2. 資料狀態

| Track | 狀態 | 內容 |
|---|---|---|
| Track1 | ✅ `/root/data/Track1` | raw_ply、3cameras_ply、map.pcd、map_downsampled_1m.pcd、init_guess、db3、images |
| Track2 | ⏸ 待 Track1 驗證程式功能正常後由使用者自行下載 | — |
| Track3 | ✅ `/root/data/Track3` | raw_ply、map.pcd、init_guess、db3（無 GNSS）、images；尚無 map 快取 |

觀察：
- PLY 軸向為 x 前、y 左、z 上，沒有絕對尺度（深度約 0.2–5 單位）。
- 幀間隔中位數 36 ms；Track3 有 11.7 ms 的近重複幀。
- init_guess 的 roll/pitch 也有雜訊（Track3 較明顯）。

## 3. 程式現況

**保留（基礎設施，重構時搬到新結構）**
- `localization.cpp`：`IndexPlyFiles`、`TimestampNsFromPlyFilename`、`LoadPlyFrame`、`LoadInitialPose`、`LoadMap`（含 cache）、`CropSubmap`、`WritePose`、`ToTransformStamped`/`ToPoseStamped`、`PublishFrame`/`PublishGlobalMap`、`RigidInverse`、`IsFinite`
- `map_modified.cpp` + launch（10/25 重構：hash 體素降採樣、ROI、稀疏體素剔除、依 leaf 自動命名）
- `visualization.cpp` + launch + `visualization.rviz`（10/25 重構：重播 result.txt＋PLY、參考軌跡、多幀疊加、倍速/區段播放）
- `include/localization/ply_sequence.h`：PLY 索引與位姿檔讀取（header-only，之後核心重構可沿用）
- `localization.launch.py`、`txt_to_idx_x_y_yaw.py`

**廢棄（有缺陷，全部重構）**
- `RunLocalization` 主迴圈：NDT 呼叫、縱/橫/垂直修正量 clamp、coast 機制、前進軸自學習、速度 EMA
- `AlignNDT`、`CameraCorrection`（pitch/yaw offset hack）、`ScalePly*` 中固定的 `ply_scale`
- `coarse_to_fine_gicp.*`、`motion_predictor.*`、`scale_solver.cpp`
- `LoadDB3Frame`/`OpenDB3File`（目前是空殼）
- yaml 中對應上述功能的參數

**已知問題**
- ~~`map_modified` 小 leaf 時 PCL VoxelGrid 溢位~~ → 10/25 已重寫為 hash 體素降採樣（1 m 結果與舊版逐點一致 496,909 點；0.5 m = 1,796,100 點）
- `localization.launch.py` 的 `bag_path` 預設寫死 `Track1.db3`
- `txt_to_idx_x_y_yaw.py` import 了 `savgol_filter`/`gaussian_filter1d`（未使用，但有違規疑慮，須移除）
- `result/` 內現有結果（Track1 98 行、Track3 31 行）都是不完整的舊 run，不具參考價值

## 4. 目標架構（重構藍圖）

依 PDF Flow：點雲處理 ＋ 地圖處理 → Scan Matching → State Update。

```
PLY ──► FramePreprocessor ──┐
                            ├─► ScanMatcher ──► StateEstimator ──► WritePose / Publish
map ──► MapManager(submap) ─┘        ▲                │
IMU ────────────────────────────────────────── predict ┘
```

| 模組 | 職責 |
|---|---|
| `FramePreprocessor` | 套用尺度、範圍/FOV 裁切、天空/離群點去除、voxel 降採樣 |
| `MapManager` | 離線產生 binary PCD 快取；以滑動 tile 快取產生子地圖，避免每幀對全圖做 CropBox |
| `ScanMatcher`（介面） | NDT / GICP 實作可切換；支援尺度估計（Sim3 或尺度搜尋）；初始化時做多假設（yaw/位置）搜尋 |
| `StateEstimator` | IMU 角速度＋等速模型預測、causal 量測更新、退化方向與發散處理（取代舊的 clamp hack） |
| `BagReader` | 從 db3 讀 IMU（以及 Track1/2 的 GNSS，用於評估），並依 PLY 時間戳對齊 |
| `LocalizationNode` | 只負責流程調度、I/O 與 publish |
| `tools/eval_ate.py` | 以 GNSS 為參考計算 Kaggle 指標（Track1/2 本地評估用） |

## 5. 任務清單

### P0 — 10/25 準備
- [x] 讀規格、盤點 workspace、寫 CLAUDE.md / STATUS.md
- [ ] （使用者）Track1 驗證完成後下載 Track2
- [x] 重構地圖降採樣 `map_modified` 與離線視覺化 `visualization`（含 launch、rviz）
- [x] 產生 map 快取：Track1 1 m / 0.5 m、Track3 1 m（Track2 待下載後產生）
- [x] bag 讀取：`tools/extract_bag.py` → `data/TrackN/ref/{imu,gnss}.csv`（Track3 無 GNSS）
- [x] `tools/eval_ate.py`：GNSS 參考軌跡＋Kaggle 公式（時間插值、yaw wrap）
- [x] 評估 G-ICP 是否取代 NDT（`matcher_bench`，見 §7）→ **結論：不採用 PCL G-ICP 取代 NDT**
- [ ] 移除 `txt_to_idx_x_y_yaw.py` 的平滑 import
- [x] launch 的 `bag_path` 預設改為 `<data_path>/<目錄名>.db3`

### P1 — 10/26 重構骨架＋第一版跑通
- [x] 拆除廢棄程式（coarse_to_fine_gicp / motion_predictor / scale_solver），建立 `ImuProcessor` / `MapManager` / `NdtMatcher` / `StateEstimator`（編進 `localization_core`）；主節點只剩 I/O 與流程
- [ ] 尺度實驗：固定尺度 vs 每幀估計，用 Track1 GNSS 驗證
- [~] 第一版 NDT＋EKF：Track1 全長跑通（E=3.88），Track3 尚未跑（無 GNSS，只能看 diag 與 Kaggle）
- [ ] 第一次本地評估並記錄

### P2 — 10/27 精度
- [x] IMU 融合進 StateEstimator（陀螺儀 yaw＋零偏狀態、姿態扣重力的前向加速度）
- [ ] 第 0 幀初始化的全域/多假設搜尋（init_guess 有雜訊）
- [ ] Track3 調參（權重最高）
- [ ] 第一批 Kaggle 提交（三個 track）

### P3 — 10/28 穩健與定稿
- [ ] 發散偵測與重定位
- [ ] 三個 track 參數定稿（各自的 yaml 或 launch 參數）
- [ ] README：完整重現指令
- [ ] 簡報

### 10/29 09:00 前
- [ ] 在 Kaggle 選定三個 track 的 compliant 提交
- [ ] 寄出簡報

### 11/05 前
- [ ] 報告（Pipeline / Contributions / Problems & Solutions / Workload / Others）
- [ ] 打包 E3 zip

## 6. 待決問題

- [x] 尺度：**8.0**（使用者實測較佳）。是否隨時間漂移仍待觀察
- [x] GNSS：**三個 track 演算法內都不使用**；僅作 Track1/2 離線評估參考（2026-10-25 決議）
- [ ] 是否使用 3cameras_ply（只有 Track1/2 有）或自行用 MapAnything 產生 Track3 點雲？
- [ ] 組號（Kaggle team name）、兩位成員學號
- [ ] Track1/2 的 baseline 分數

## 7. 實驗紀錄

| 日期 | commit | Track | 設定摘要 | 本地 E（GNSS 參考） | Kaggle public | 備註 |
|---|---|---|---|---|---|---|
| 10/25 | 工作區（03654ae+未提交） | T1 前 600 幀 | 現有方案（NDT r3 + 限幅/coast），scale 8 | 3.10（rmse_p 2.12, yaw 4.92°） | — | 使用者正在跑的全長 run，取前 600 幀 |
| 10/25 | bench | T1 前 600 幀 | 純追蹤：等速預測＋配準、無限幅，NDT r3 / 1 m 地圖 | 10.66 | — | 發散 |
| 10/25 | bench | T1 前 600 幀 | 同上，NDT r2 / 0.5 m 子地圖 | 57.5 | — | 發散 |
| 10/25 | bench | T1 前 600 幀 | 同上，G-ICP / 1 m 地圖 | 92.9 | — | 600 幀中 455 幀被拒（每幀修正 2–3 m） |
| 10/25 | bench | T1 前 600 幀 | 同上，G-ICP / 0.5 m 子地圖 | 132.5 | — | 578 幀被拒 |
| 10/25 | bench guess 模式 | T1 22 幀 × 7 擾動 | 單幀配準，起點=GNSS xy/yaw（roll/pitch/z 取自現有結果）±1 m 縱/橫、±3° | NDT r2 1.22、r3 1.25、r5 2.11；G-ICP c1 1.84、c2 2.33、0.5 m c1 2.06 | — | 詳見下方分析 |

| 10/25 | 工作區舊版 | T1 全長（跑到 2481/3011 被手動停止） | 舊 NDT r3＋限幅/coast，scale 8 | 75.6（rmse_p 71.9, yaw 18.7°）；前 1700 幀 ≈ 2.4–3.1 | — | 約 1750 幀起發散，見下方分析 |
| 10/25 | worktree imu-ekf | T1 全長 | EKF＋IMU，單起點 NDT r2，accel_gain 1，psp 0.3 | 4.21（rmse_p 3.54, yaw 3.34°） | — | **不發散**；但對參數極敏感，見下 |
| 10/25 | 同上 | T1 全長 | 消融：accel_gain 0（只靠 NDT 修速度） | 571 | — | 車幾乎不動（v≈0），NDT 縱向拉不動，加速度計是必要的 |
| 10/25 | 同上 | T1 全長 | 單起點 NDT，改 psp 0.1／0.6、r3、lon 0.5／2.0 | 49／27／68／39／99 | — | 全部發散：縱向一旦偏 >幾 m，NDT 拉不回 |
| 10/25 | 同上 | T1 全長 | 多起點（縱向 0,±1.5,±3，取 NDT probability 最大），r2 | 577（4 組皆是） | — | 起步即被拉向「後方」候選，v 被學成≈0 後鎖死 |
| 10/25 | 同上 | T1 全長 | 多起點＋r3：psp 0.1／0.3／0.6、lon 0.5／2.0 | 3.88／3.81／107／3.75／3.79 | — | 除 psp 0.6 外穩定 |
| 10/25 | 同上（預設值） | T1 全長 | 多起點＋r3、psp 0.1（現行 yaml 預設） | **3.88**（rmse_p 3.18, yaw 3.51°） | — | 確定性可重現；前 300 幀 rmse 7.0 m（lon +4.4）、1800–2400 幀 yaw 偏 +5.6° |

**舊版 Track1 全長 run 評估（10/25，2481 幀）**
- 分段：0–300 幀 rmse_p 2.5–3.0 m（yaw 6–7°，起步低速段）；300–1600 幀 0.8–1.7 m（縱/橫誤差 std 各約 0.9 m，平均偏差 lon +0.45 / lat +0.19 m）；1650–1850 幀 yaw 誤差先升到 9–15°、橫向 2–4 m；1875 幀起縱向線性發散（約 −0.4 m/frame），2400 幀誤差 ≈ 220 m。
- 發散機制：估計速度在 1875 後掉到 1–2 m/s，GT 仍約 12 m/s。原因鏈：①yaw 先漂（旋轉修正限幅 1.5°/幀，追不回 10°+）→ ②NDT 結果被 `divergence_*` 整幀拒絕並 coast → ③速度 EMA 只在「被採納」的幀更新，且量的是被 `max_long_correction=0.5` 截斷後的位移 → 速度被往下拉、永遠回不來 → ④縱向誤差線性累積。限幅/coast 是造成不可恢復的設計缺陷，不是調參問題。
- 估計速度本身也很吵（v_est 與 GT 差 ±2–4 m/s，例如 900 幀 7.4 vs 10.1），等速模型品質不足；IMU 尚未使用。
- 結論：舊版不可救（與 §3 判定一致），全部移除限幅/coast/速度 EMA/前進軸自學習。

**IMU＋EKF 設計與發現（10/25）**
- 狀態 `[x, y, yaw, v, b_g, beta]`：beta＝行進方向相對車體 x 軸的偏角（取代舊的 camera_yaw_offset／前進軸自學習）。NDT 當 (x,y,yaw) 量測，縱向 σ 大於橫向；馬氏距離超過門檻只**放大 R**，不丟棄、不截斷修正量。z/roll/pitch 不進濾波器，以固定比例向 NDT 靠攏。
- IMU 資料：gyro wz 即 yaw rate（5 s 視窗對 GNSS 斜率 0.92），**零偏約 −0.004 rad/s（110 s 累積 ~28°）必須估計**；Track1 第 0 幀前有 165 個靜止樣本可初估，Track3 只有 4 個（改在線估，σ 0.02）。
- 加速度計：用 IMU 內建 orientation 扣重力後從靜止積分，100 s 內與 GNSS 速度差約 1 m/s；用加速度低通估重力方向或高通濾波都不行。**速度的唯一可靠來源是它**，NDT 的縱向約束弱。
- 發散根因（NDT 縱向收斂域窄）沒有消除：目前穩定區間很窄（psp 0.6 即發散）。多起點在 r3 有效、在 r2 反而有害，推測 NDT 縱向最佳點有系統性偏後（尺度／形狀失真）。下一步應處理縱向觀測：每幀尺度估計、前處理（去遠處點）、或用先驗加權選起點，而不是只看 probability。
- 注意：NDT probability 選起點未加先驗，是目前最脆弱的環節。

**G-ICP vs NDT 分析（10/25）**
- NDT 從參考位姿出發誤差小，但幾乎不修正擾動：縱向 ±1 m 仍剩 0.7–0.97 m、橫向 +1 m 仍剩 0.99 m，yaw ±3° 只修回到約 2–2.8°。它的「準」主要來自起點本來就準，收斂域很窄。
- G-ICP 收斂到一個與起點無關的固定點（收斂域較寬），但相對 GNSS 有一致的縱向 +0.55 m 偏差與 1–1.7° 的 yaw 誤差。純追蹤時每幀跳 2–3 m，非常不穩定。
- 兩者速度相近（單執行緒約 60 ms/幀）；PCL 1.14 的 GICP 沒有多執行緒。
- 結論：瓶頸不在配準器選擇。影像點雲在縱向約束弱、形狀有失真，改進重點應放在 (1) 狀態估計（IMU yaw rate＋速度模型）與 (2) 點雲前處理（去除遠處/天空/失真點）；NDT 繼續當核心，resolution 2 略優於 3。
- 注意：GNSS 參考點與 Kaggle GT 的參考點可能有約 0.5 m 的 lever arm 差異（init_guess 相對 GNSS 為縱向 −0.49、橫向 +0.25 m），本地 E 的絕對值僅供相對比較。
- PLY body 的 roll 約 −6~−8°、pitch 約 1~6°，是持續存在的姿態，不是 init 的雜訊。

## 7.1 延遲優化（分支 perf/latency-opt，基於 master 138d6df）

目標：不改變輸出位姿，降低每幀延遲。基準 = master 的 `Track1_result.txt`（3011 幀）。

| 項目 | 做法 | 為何無損 |
|---|---|---|
| 多起點 NDT 平行 | 每個起點一個獨立 NDT 實例，OpenMP 平行（`ndt_threads`，0=每起點一條） | 每個實例計算與序列版相同，勝出規則不變（依序比較、機率嚴格較大者勝） |
| fitness 只算勝出者 | `getFitnessScore` 會重建 kd-tree，原本 5 起點各算一次 | 落選者的 fitness 不會被使用 |
| PLY 只讀一次 | 彩色點雲只在 `publish_frames` 時才轉 | 輸入點雲相同 |
| 背景預取下一幀 | 讀檔＋縮放＋降採樣用 `std::async` 提前做 | 只用該幀自己的資料，不看未來位姿，仍 causal |
| 分階段計時 | diag.csv 新增 load_ms / wait_ms / map_ms / ndt_ms | — |

結果（Track1 全長，8 核）：位姿與基準 **逐位元一致**（`cmp` 通過）。每幀 ms（不含讀檔）：基準 mean 294 / median 201 / p95 827，優化後 mean 126 / median 84 / p95 343；讀檔約 56 ms 已移到背景（主執行緒平均只等 0.5 ms）。
⚠ 基準的計時是在同時有多組 run 競爭 CPU 時取得，倍率（約 2.3×，含讀檔約 2.9×）偏樂觀，需在空閒 CPU 下重測 master 版確認。
**NDT 迭代瓶頸量測（Track1 全長，diag.csv 新增 iter_max/iter_min/iter_best/start_ms_max/start_ms_sum）**
- 迭代數（最慢起點）mean 14.0 / p50 14 / p90 23 / p99 30，撞滿 35 次僅 0.2%；勝出起點 mean 6.6、p90 16；落選起點最少 mean 2.1。
- 單次迭代約 10.7 ms（p50 8.3）；5 起點總工作量 397 ms vs 最慢起點 129 ms → 每幀耗時由「迭代數最多的起點」決定，不是收斂失敗。
- 起點數 5 < 核心數 8，動態派發無助益；要再降只能讓「單次 align 內部」平行。

**失敗嘗試：直接換成 koide3/ndt_omp（commit 5495fd9）**
- 方法：起點序列、單次 align 內逐點導數 OpenMP 平行（KDTREE 鄰域，同參數）。
- 結果：第 0 幀位姿就與基準差 1.4 m，前 600 幀最大差 6.2 m / yaw 3.7°，fitness 最大差 0.048，迭代數也不同（best 9.5 vs 6.6）。
  → 不是捨入差異，是與 PCL 1.14 NDT 行為不同的實作；不符合 B 級驗收（< 1 mm / 0.01°），**已退回**，程式未保留。
- 教訓：多起點 + EKF 對 NDT 的細節很敏感，「換一個相近的 NDT 實作」不算無損。

**保留 PCL 加總順序的平行 NDT（`OrderedParallelNdt`，已實作）**
- 做法：子類別覆寫 `computeTransformation / computeStepLengthMT / computeDerivatives / computeHessian`（PCL 1.14 的數學逐行保留；`computeDerivatives` 不是虛擬函式，所以呼叫它的兩個函式也要覆寫）。
  每個（點，鄰居）的 score/gradient/hessian 項平行算出並存進「每 128 點一個」的緩衝，再依區塊編號單執行緒逐項 `+=`，浮點加總順序與 PCL 相同。
- 驗證：Track1 全長 3011 幀與 master 基準 `cmp` **逐位元一致**（`ndt_point_threads` 取 1、8、自動 6 都一致）；結果與執行緒數無關。
- 踩到的效能坑（皆已修）：①內層 `omp parallel` 包在外層 `omp parallel for num_threads(1)` 裡，libgomp 對巢狀區域不使用執行緒池，每次呼叫都重建執行緒（平行階段 13.8 s → 8.7 s）→ 單執行緒起點迴圈改走普通迴圈；
  ②核心快慢不一，等分範圍被最慢者拖住 → 小區塊 + 動態排程；③7–8 條 OpenMP 執行緒 + 主執行緒 + 預取執行緒 > 8 核，自旋等待下會退化（7 條：144 ms）→ 自動執行緒數 = 核心數 − 2。
- 全序列量測（機器相對空閒，Track1 前 300 幀）：全序列 137 ms/幀；多起點平行 ≈108；單次 align 內 4/5/6 條 passive：63/59/62；6 條 active 等待 53（需環境變數 `OMP_WAIT_POLICY=active`，未採用，避免依賴環境與過度訂閱風險）。
  ⚠ 全長 run 時另有 4 組全長測試同時在跑（load 8），延遲數字（284 ms）無效。
- **ABC 對照（Track1 前 600 幀，各 3 次、時間上交錯；⚠ 整段期間 load 約 3，另有 3 組 imu-ekf 全長 run 同時在跑，絕對值偏高且不乾淨，只有相對倍率有參考價值）**
  A = master（序列單執行緒）、B = 多起點平行（ea64cbd，`ndt_point_threads:=1`）、C = 新版預設（自動 6 條）。

  | 設定 | ms/幀（不含讀檔）3 次 | 中位數 | p95 | 牆鐘 ms/幀 |
  |---|---|---|---|---|
  | A | 512 / 564 / 561 | 561 | ≈1700 | 645 |
  | B | 243 / 267 / 268 | 267 | ≈730 | 269 |
  | C | 110 / 102 / 110 | 110 | ≈295 | 112 |

  C 比 A 快約 5.1×（牆鐘 5.8×），比 B 快約 2.4×。九份輸出位姿 `cmp` 全部逐位元一致。
  A 的絕對值（512–564 ms）比 12:22 同版前 600 幀的 239 ms 高一倍以上，推測是這台 CPU 核心大小不一、程序被排到慢核心，**未驗證**。
  A1 只在結尾約 1 分鐘與別組重疊，比 A2/A3 低約 10%。待機器完全空閒（或 imu-ekf 實驗暫停）後需重測絕對延遲。
- 先前「5 起點總工作量 397 ms」是在其他 run 搶 CPU 時量的，高估了；乾淨的全序列是 137 ms。

（舊）下一步候選：NDT 迭代本身（目前瓶頸，受最慢起點限制）、自訂 ASCII PLY 解析。

## 8. Kaggle 提交紀錄

| 日期時間 | Track | 對應實驗 | Public | 當日已用 | 備註 |
|---|---|---|---|---|---|
| | | | | | |
