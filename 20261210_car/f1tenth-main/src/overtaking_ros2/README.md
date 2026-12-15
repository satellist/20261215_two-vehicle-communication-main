# 實車超車節點 · ROS 2 Humble

這個分支可單獨放入車上電腦建置。五個節點使用即時 ROS 訊息、系統時鐘與車輛 TF。啟動後可從候選路徑一路觀察到 Ackermann 指令。預設指令流向演算法輸出 `/overtaking/drive`。隨附的兩張地圖仍屬 Stage B，幾何資料保留 `planning_allowed=false`。此版本可用於車上接線、運算與輪台前的檢查，實際行駛仍需完成地圖、車身模型、轉向方向及底盤仲裁驗收。

## 建置與啟動

在這份 repo 的根目錄執行。已有 ROS 2 Humble、colcon 並初始化 rosdep 的車上電腦可使用下列命令。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/f1tenth_overtaking_core src/overtaking_msgs src/car_control src/overtaking_ros2 --ignore-src -r -y
colcon build --packages-up-to overtaking_ros2
source install/setup.bash
ros2 launch overtaking_ros2 vehicle.launch.py
```

預設載入 `my_map`。另一張圖可用 `map_id:=new`（自動啟用低速單軌積分細分步 `integration_substeps:=10`）。所有路徑由已安裝的 package share 解析。節點可以先啟動等待訊息，預設輸入名稱是本分支約定的接線位置。用 `ros2 launch overtaking_ros2 vehicle.launch.py --show-args` 查看全部可調整參數，包含：

- 地圖與模型：`map_id`（預設 `my_map`）、`manifest_sha256`、`model_file`
- 前車輸入模式：`opponent_input_mode`（`odometry` 或 `point_fixed_speed`）、`opponent_point_topic`、`opponent_speed_mps`（預設 `0.6`）
- 決策與 Jetson 執行設定：`integration_substeps`（預設空字串：`new` 自動為 `10`，其餘 `1`）、`cost_switch_margin`（同側遲滯門檻，預設 `0.0`）、`numba_cache_dir`（預設 `~/.cache/f1tenth_overtaking_numba`）
- 外部狀態整合：已有其他節點提供相同格式的 `/overtaking/relative_state` 時，加上 `start_relative_state:=false`，由該發布者提供狀態。

## 五個節點的資料流與架構圖

下列短名稱均位於 `/overtaking`。地圖公告使用 reliable、transient local、depth 1，後啟動的節點也能讀到。規劃 topic 使用 reliable、depth 1，里程計與轉向輸入採用 sensor-data QoS。

| 節點 | 讀取或訂閱 | 任務與發布 | 尚需車上確認 |
|---|---|---|---|
| `map_assets` | 安裝好的地圖資產與固定 SHA-256 | 啟動時驗證檔案並發布 `map_assets` 的地圖、幾何與安全域識別碼 | 定位使用的地圖、原點與方向一致，完成實際賽道驗證 |
| `relative_state` | 自車里程計與轉向回授、對車里程計或位置點、離線地圖幾何與 `u_sites` 查表 | 對齊量測時間，以 20 Hz 追蹤並投影至 Frenet 座標，發布 `relative_state`（含間距、相對速度、`static_projection_matches`、量測有效性與原因） | 自車與對車的實際發布者、轉向與側向速度來源，見下節 |
| `path_generation` | `map_assets`、`relative_state`、`planning_policy` | 重用有效的靜態 Frenet 投影，對同一筆狀態生成五個候選槽位，依序執行 40 ms 預算 B-spline 修復、曲率與三圓車身檢查，發布 `candidate_paths` | 量測車上延遲與車身尺寸 |
| `overtaking_decision` | `map_assets`、`relative_state`、`candidate_paths` | 發布 `planning_policy` 指定中心線或回正策略，以單軌動力 rollout 與三圓碰撞檢查篩選安全候選，並以加權成本選路（`WeightedFastCostPolicyV1`）與同側遲滯決定巡航、超車、跟車、回正或停止，發布 `target_path` | 校正模型及轉向延遲，量測截止時間內成功選路比例 |
| `pure_pursuit` | `target_path`、TF 的 `map → ego_body_frame` | 沿所選點列以 `OpenCandidatePP` 取前視點，發布 `/overtaking/drive` 與 `/pure_pursuit/target_marker` | 輪台核對正負號、轉向上限、底盤仲裁與急停 |

```mermaid
flowchart TD
  subgraph IN["外部輸入與離線資產"]
    EGO["/overtaking/input/ego_odom 與 /overtaking/input/steering"]
    OPP["前車輸入: opponent_odom 或 opponent_point 等速模式"]
    MAP["離線地圖資產包: geometry + domain u_sites + 5mm footprint_lookup"]
    TF["自車 TF: map -> base_link"]
  end

  subgraph NODES["overtaking 命名空間 5 個即時節點"]
    MA["map_assets: 驗 SHA-256 並公告地圖識別碼"]
    RS["relative_state (20 Hz): 時間對齊 / Frenet 追蹤 / 等速前車處理"]
    PG["path_generation: 5 槽位生成 / 40 ms B-spline 修復 / 三圓檢查"]
    OD["overtaking_decision (10 Hz 管線): 單軌 Rollout / 狀態機 / 加權成本選路"]
    PP["pure_pursuit (20 Hz): OpenCandidatePP 前視追蹤"]
  end

  subgraph OUT["底盤安全介面"]
    DRV["/overtaking/drive (AckermannDriveStamped)"]
    MUX["車上仲裁 / 急停 / 逾時保護 -> /drive -> VESC"]
  end

  MAP --> MA
  MA -->|"/overtaking/map_assets"| PG
  MA -->|"/overtaking/map_assets"| OD
  MAP -->|"geometry + domain u_sites"| RS

  EGO --> RS
  OPP --> RS

  RS -->|"/overtaking/relative_state 含 static_projection_matches"| PG
  RS -->|"/overtaking/relative_state"| OD

  OD -->|"/overtaking/planning_policy: 中線或回正"| PG
  PG -->|"/overtaking/candidate_paths: 5 槽位點列與有效性"| OD

  OD -->|"/overtaking/target_path: 模式 + 點列 + 目標速度"| PP
  TF --> PP
  PP --> DRV
  DRV --> MUX
```

### 決策狀態機與加權成本選路流程

```mermaid
flowchart LR
  INP["收到 5 個候選路徑與自車/前車狀態"] --> ROLL["單軌動力 Rollout + 車對車/車對牆三圓淨距預測"]
  ROLL --> SM{"狀態機: two_car_decision.py"}

  SM -->|"前方淨空 / 中線安全"| CR["CRUISE: 沿中線巡航"]
  SM -->|"中線受阻且具備超車條件"| SIDE["篩選側向安全候選池: 2, 4, 1, 5 或同側 2, 1 / 4, 5"]
  SM -->|"無安全側向超車路"| FOL["FOLLOW: 依跟車間距降速跟車"]
  SM -->|"已超過前車 >= 1.0 m 且中線安全"| RET["RETURN: 切回中線後轉 CRUISE"]
  SM -->|"無安全解或量測失效"| STP["STOP / YIELD: 零速停車"]

  SIDE --> COST["WeightedFastCostPolicyV1 加權排序: 長度 0.10 + 淨距不足 0.05 + 前進量 0.85"]
  COST --> HYST["同側遲滯: cost_switch_margin + record_cost_execution"]
  HYST --> PASS["PASS: 發布最佳超車路徑與速度"]
```

## relative_state 的訊息格式與待確認接線

| 預設 topic | 型別與必要欄位 | 需與車上團隊確認 |
|---|---|---|
| `/overtaking/input/ego_odom` | `nav_msgs/msg/Odometry`。pose 在 `map`，child 預設 `base_link`。twist 在車體座標，`linear.x/y` 為前向／側向速度 m/s，`angular.z` 為偏航角速度 rad/s | 定位與速度的時間對齊、車體參考點與 TF 一致。VESC 若只量到前向速度，側速須由估測器提供。不可把未量測欄位的預設零值當成有效量測 |
| `/overtaking/input/opponent_odom` | 同型別，pose 在同一 `map`，child 預設 `opponent/base_link`，提供前向速度 | 對車定位來源、車體參考點、時鐘同步、遺失偵測 |
| `/overtaking/input/opponent_point` | 位置模式使用 `geometry_msgs/msg/PointStamped`，`frame_id=map`，x、y 為前車車體原點的位置（m），z 填 0 | 兩車地圖原點、方向、尺度與定位標記到車體原點的偏移 |
| `/overtaking/input/steering` | `overtaking_msgs/msg/SteeringState`。ego 車體 frame、量測時間、實際前輪角、仲裁後保持的指令、最近兩個 10 ms 模型步的延遲輸入（新到舊），以及 50 ms 控制週期內的相位 0–4 | 轉角回授／估測、指令歷史、相位與實際延遲。所有角度使用 rad、左轉為正，須在同一時基對齊 |
| `/overtaking/relative_state` | `overtaking_msgs/msg/RelativeState`。包含 state ID、geometry ID、兩車時間戳、Frenet 狀態（含 `VehicleState.static_projection_matches` 靜態投影重用標記，預設 `false` 時安全回退重算）、對車狀態與 `rollout_valid` | 若由別人完成整合，可直接發布此格式，且只有一個發布者。可用 `ros2 interface show overtaking_msgs/msg/RelativeState` 看完整欄位 |

內建節點以 20 Hz 檢查最新量測，接受齡期 150 ms 以內、兩車時間差 30 ms 以內的新資料對。初次定位假設兩車相隔小於半圈，再以展開的弧長跨圈追蹤。`delta_s_unwrapped_m` 正值代表對車在前。兩車定位齊全時即可看候選路徑。轉向回授缺少、過期或未對齊時，決策輸出 `STOP`。遇到定位跳躍造成 `reinitialization_required`，先確認兩車位置，再重新啟動以建立新追蹤序列。

### 前車只提供位置時的接法

預設 `opponent_input_mode:=odometry`。位置模式的固定車速參數為 `opponent_speed_mps`，單位 m/s。預設值 **0.6** 集中在 [vehicle.launch.py](launch/vehicle.launch.py) 開頭的 `DEFAULT_OPPONENT_SPEED_MPS`。使用預設速度只需執行 `ros2 launch overtaking_ros2 vehicle.launch.py opponent_input_mode:=point_fixed_speed`。單次實驗可在命令開頭設定速度並覆寫預設值。

```bash
OPPONENT_SPEED_MPS=0.45
ros2 launch overtaking_ros2 vehicle.launch.py \
  opponent_input_mode:=point_fixed_speed \
  opponent_point_topic:=/overtaking/input/opponent_point \
  opponent_speed_mps:="$OPPONENT_SPEED_MPS"
```

前車每次定位後發布一筆 `PointStamped`，以專用 topic 標示前車身分。`header.stamp` 填位置的原始量測時間，例如相機曝光時間。兩台電腦採系統時間（`use_sim_time=false`），以後車為時鐘基準，前車用 chrony 同步。舊位置應保留原始時間戳。後車以自己的 odometry 量測時間配對，沿用上列 150 ms 齡期及 30 ms 時差限制。輸出保留雙方的 `pose_stamp`，有效資料對的外層時間取較晚者。

位置模式將實測 x、y 投影到賽道，保留橫向偏移 d，以當地中線正向切線估計車頭方向。前車速度設定須有限且介於 0 與 `max_tracking_speed_mps` 之間，`opponent.speed_source=SPEED_FIXED`（3），`speed_stamp` 表示此設定套用到哪一筆位置。若前車仍持續發布位置但實際減速，預測仍使用設定速度。後車的里程計與轉向回授依上表接入。

## 地圖、選路與更新頻率

- `prepare_map_assets` 是離線工具。隨附中線、Frenet 安全域、5 mm XY 三圓中心查表與原始 PGM/YAML。執行時各節點從同一版本讀檔。在不確定的格點仍執行原有精確碰撞檢查。資產可透過 `ros2 run overtaking_ros2 prepare_map_assets --help` 重新建立。新的資產需以工具輸出的 manifest SHA-256 傳入 launch。
- `my_map` 的 Frenet 網格為 1 mm、規劃長 3 m。`new` 的 Frenet 網格為 5 mm、規劃長 1.45 m。有效候選沿參考弧長約每 2 cm 取一點。決策發布整條局部點列及 `target_speed_mps`，由既有 PP 選取前視點。
- 決策使用 100 ms 的軟體計時器。每次發布上一輪已完成且仍有效的結果，並對最新狀態提出下一輪請求。候選與決策用相同的 state ID 和期限配對。無法在本輪完成、資料失效或沒有可行軌跡時，發布具原因的零速 `STOP`。無法超車時，既有選路器會先檢查安全跟車方案。運算在背景執行，逾期結果捨棄。Python、DDS 與 Linux 的排程仍有抖動，實車需分別量測發布率和有效規劃比例。
- PP 控制週期 50 ms，追蹤有效路徑最長至來源時間加 250 ms，TF 齡期上限 150 ms。收到 `STOP`、軌跡過期或 TF 無效便輸出零速。直接啟動原本的 CSV 模式仍使用原本的入口與設定。
- 預測步長為 10 ms（`new` 地圖於 `vehicle.launch.py` 自動啟用 `integration_substeps:=10`，即 1 ms 細分積分以維持低速單軌模型數值穩定，其餘地圖預設 `1`）。原有動力模型與三圓檢查保留，模型轉向更新對齊 PP 的 50 ms 控制週期。`config/vehicle_model.yaml` 提供初始參數，規劃曲率上限、預測器及 PP 共用轉角限制與軸距。隨附初值為 0.42 rad、0.33 m，轉向比例與符號仍須實測。車身 0.51 × 0.27 m 若有變更，應一併重建地圖查表。
- **Jetson 實車運行最佳化**：`vehicle.launch.py` 會自動對所有節點設定單執行緒 BLAS/OMP（`OPENBLAS_NUM_THREADS=1`、`OMP_NUM_THREADS=1`、`MKL_NUM_THREADS=1`、`NUMEXPR_NUM_THREADS=1`、`NUMBA_NUM_THREADS=1`）避免多節點執行緒互搶，並自動設定可寫的 `NUMBA_CACHE_DIR`（預設 `~/.cache/f1tenth_overtaking_numba`，可用 `numba_cache_dir:=...` 覆寫）讓重啟後直接載入已編譯機器碼。四個運算節點（`relative_state`、`path_generation`、`overtaking_decision`、`pure_pursuit`）皆在載圖／啟動階段完成所有 Numba kernel 預熱後執行 `gc.collect()` 與 `gc.freeze()`，消除控制迴圈內的冷編譯逾時與 Gen-2 GC 停頓。`relative_state` 亦會隨 `VehicleState.static_projection_matches` 傳遞可重用標記，使 `path_generation` 略過重複的靜態 Frenet 投影計算。

## 車上觀察

```bash
ros2 node list
ros2 topic hz /overtaking/target_path
ros2 topic echo /overtaking/relative_state --field reason
ros2 topic echo /overtaking/candidate_paths --once
ros2 topic echo /overtaking/target_path --field reason
ros2 topic echo /overtaking/drive --field drive
```

可比對 `state_id`、`plan_id`、`candidate_id`、點列、目標速度以及各候選的 `rejection_reason`。找到 `no_timely_plan` 表示該輪沒有及時可用的結果。底盤整合點是 `/overtaking/drive → 車上的仲裁、急停與命令逾時保護 → /drive → VESC bridge`。這份 launch 啟動到演算法輸出為止，定位、TF 和底盤各自由車上原本的 bringup 負責。

## 檔案安排與測試

| 路徑 | 用途 |
|---|---|
| `src/overtaking_msgs/msg/` | 對外訊息與欄位定義 |
| `src/f1tenth_overtaking_core/` | 原本的幾何、生成、選路、動力預測與追蹤演算法，以及上游來源與對照測試 |
| `src/overtaking_ros2/` | 四個 ROS 節點、離線資產工具、兩份地圖、車輛參數與統一 launch |
| `src/car_control/` | 原 repo 的 Pure Pursuit 加上局部軌跡訂閱模式 |

在獨立的 Humble 測試電腦上，從 repo 根目錄載入剛建置的 overlay 後可執行下列整合測試。它會自行啟動五個節點，透過 ROS 即時提供測試量測，檢查候選、決策、PP 和失聯停車。請使用獨立的 ROS domain。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=76 python3 src/overtaking_ros2/test/check_vehicle_launch.py
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=76 python3 src/overtaking_ros2/test/check_vehicle_launch.py --point-fixed-speed
```

### 9b24294 規劃核心與對照方式

規劃核心已同步至 `f1tenth_benchmarks` 最新 `master`（`9b24294`，含 PR #26 全套提速與防呆修正）。兩份地圖的離線 Frenet 安全域包含弧長到曲線參數的對照值（`u_sites`），五個候選共用參考曲線取樣。三圓中心落在已證實安全的 5 mm 格點時略過逐像素檢查，其餘位置使用原始佔據地圖精查，且單一候選只計算一次三圓中心座標。候選修復沿用模擬器的 40 ms 共用時間預算，並在 `BudgetedDomainGenerator` 初始化時預先編譯四個 B-spline 修復 Numba kernel，避免冷啟動編譯吃掉修復預算。

決策節點從同一筆自車狀態、實測轉角、轉向延遲與控制相位開始做單軌 rollout（`new` 地圖預設 `integration_substeps=10`，`my_map` 為 `1`）。前車設為 `point_fixed_speed` 時，使用量測位置、當地中線切線方向及 `opponent_speed_mps`（預設 0.6 m/s），實際橫向偏移會保留；Odometry 模式仍使用量測速度。通過安全檢查的側向選項才會進入加權排序，依序評估路徑長度、與前車的淨距不足量、前進量成本。預設權重為 0.10、0.05、0.85，正規化尺度為 3.0、0.2、1.0 m，淨距參考值為 0.2 m，並提供 `cost_switch_margin`（預設 0.0）與 `record_cost_execution` 同側遲滯接線。安全跟車及零速輸出的條件仍由狀態機判定。

在具有模擬器依賴的環境，將下列三個變數分別指向 `9b24294` 模擬器 checkout、本 ROS2 repo、包含兩份 `*_phase2/frames.json.gz` 的驗證資料夾。兩個規劃器使用同一份車輛參數、地圖與對應的積分細分步（`my_map` 為 1、`new` 為 10）。測試同時比對選路原因、候選編號、速度、選中路徑的點列與成本排序。第二個情境用較遠的等速前車及已在超車的狀態，專門測試同側有多條安全路徑時的排序。

```bash
cd "$SIM_ROOT"
export PYTHONPATH="$ROS_ROOT/src/f1tenth_overtaking_core:$SIM_ROOT:$SIM_ROOT/trajectory_planning_helpers"
export OPENBLAS_NUM_THREADS=1
for track in my_map new; do
  bundle="$ROS_ROOT/src/overtaking_ros2/maps/$track/v1"
  frames="$VALIDATION_ROOT/${track}_phase2/frames.json.gz"
  model="$ROS_ROOT/src/overtaking_ros2/config/vehicle_model.yaml"
  check="$ROS_ROOT/src/f1tenth_overtaking_core/test/check_upstream_parity.py"
  python3 "$check" "$bundle" "$frames" "$model"
  python3 "$check" "$bundle" "$frames" "$model" --side-continuation
done
```

核心耗時計入候選生成、路徑取樣、rollout 和選路，排除重複的第一筆預熱輸入並於預熱後執行 `frozen_startup_gc()`。ROS 實際發布還會受到 DDS 傳輸、訊息轉換及節點排程影響。上面的五節點整合測試另行統計正常有效輸入期間的 `TargetPath.reason`，可核對 10 Hz 中幾輪產生有效路徑、幾輪輸出 `no_timely_plan`。

#### 本機驗證結果

測試機為 Ryzen 9 9950X，核心比對使用 `f1tenth-sim:full`，五節點測試使用 `f1tenth-ros2-overtaking-check:local`。兩個版本使用相同情境、車輛模型、積分細分步及單執行緒 OpenBLAS 設定。下表為一次量測的 100 ms 內完成輪數與中位數／P95 耗時。

| 地圖與情境 | 模擬器 9b24294 (≤100 ms / p50 / p95) | ROS2 核心 (≤100 ms / p50 / p95) | 選路、點列及速度符合輪數 |
|---|---:|---:|---:|
| my_map 原始車位 (`substeps=1`) | 120/120（4.64 / 12.34 ms） | 120/120（4.32 / 12.34 ms） | 120/120 |
| my_map 超車續行 (`substeps=1`) | 120/120（3.74 / 11.61 ms） | 120/120（3.85 / 12.04 ms） | 120/120 |
| new 原始車位 (`substeps=10`) | 119/120（8.38 / 12.54 ms） | 120/120（8.58 / 12.65 ms） | 120/120 |
| new 超車續行 (`substeps=10`) | 120/120（8.99 / 12.53 ms） | 120/120（9.18 / 12.80 ms） | 120/120 |

兩張地圖合計有 125 次同時存在多個安全選項，各選項排名一致。候選編號與目標速度按值比對，路徑點各座標容許絕對誤差 1e-7 m。三圓查表另以每張圖 120 批候選與逐姿態精查比對，有效性及首次碰撞樣本均相同（`my_map` 中位數 0.73 ms、僅 513 次精查；`new` 中位數 0.53 ms、僅 144 次精查）。

ROS2 五節點整合測試（含跨節點 `static_projection_matches=True` 驗證、失聯與錯誤注入停車驗證、以及 `NUMBA_CACHE_DIR` 磁碟快取驗證，共產生 38 個快取檔，重啟節點載入時間由約 1.1 s 降至約 0.03 s）：

- `my_map` Odometry：118/120 輪有效（1 輪首拍回授切換、1 輪首拍管線啟動 `no_timely_plan`）。
- `my_map` 等速前車 `point_fixed_speed`（0.6 m/s）：117/120 輪有效；自訂 0.45 m/s：119/120 輪有效（僅首拍 1 輪 `no_timely_plan`）。
- `new` 等速前車 `point_fixed_speed`（0.6 m/s、`substeps=10`）：118/120 輪有效（僅首拍回授與啟動各 1 輪）；Odometry：108/120 輪有效（測試腳本 25 Hz 發布節奏造成 5 輪輸入時差超限）。這些比例包含主機排程影響；40 ms 候選修復預算也可能使不同負載下可用的候選集合不同。
