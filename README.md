# 雙車通訊與超車（20261215）

兩台 F1TENTH 車：後車 **yahboom** 負責超車，前車 **chanky** 等速繞圈、不讓路。兩車透過 ESP32-C3（`car_v2v`）交換位置。

## 資料夾內容

| 路徑 | 內容 |
|---|---|
| `20261210_car/` | 後車 yahboom 的整個工作區（`f1tenth-main/`、地圖 `map/`、校正 `calibration/`、工作紀錄） |
| `20261210_f1_oldcar/` | 前車 chanky 的工作區 |
| `maps/` | 雙車共用 / 收到的地圖 |
| `yahboom_20261210.tar.gz` | 後車**修改前**的原版封存（比對用） |
| `chanky_20261210.tar.gz` | 前車原版封存 |

兩台車的雙擊啟動器 `F1TENTH控制台`（aarch64 執行檔）依照 `.gitignore` 沒有上傳。編譯方式見下方「雙擊圖示開 GUI」。

## 相對於 20261210 原版的修改

第 1～3 項是後車 `20261210_car/f1tenth-main/src/` 的修改，第 4 項兩台車都有改。前車的程式除了第 4 項之外，跟 `chanky_20261210.tar.gz` 相同。

### 1. 超車決策換成 overtake 版（加權成本選路）

`f1tenth_overtaking_core`、`overtaking_ros2`、`overtaking_msgs` 三個套件換成 `overtake` 的版本（同步自 f1tenth_benchmarks `9b24294`）。`car_overtake` 跟著調整。

- **選路方式：** 有好幾條安全的側向路徑時，改用 `WeightedFastCostPolicyV1` 加權成本。
  - 權重維持原版：路徑長度 0.10、與前車淨距不足 0.05、前進量 0.85。
  - 另外有同側遲滯 `cost_switch_margin`，預設 0.0。
  - 狀態機（巡航 / 跟車 / 超車 / 回正 / 停車）不變，安全檢查沒有放寬。
  - 成本計算失敗時退回舊版規則。
- **運算：**
  - 新增參考線查表（`reference_lookup`）和五條候選共用的取樣快取。
  - 載入地圖時會先預熱 Numba kernel。
  - 選路從約 6 ms 降到約 1 ms。
- **launch 新參數：** `cost_switch_margin`（預設 0.0）、`integration_substeps`（預設 1）。所有節點的 BLAS/OMP 改成單執行緒。
- **訊息：** `VehicleState.msg` 新增 `SPEED_FIXED=3` 和 `static_projection_matches`。
- **地圖資產：** 新舊核心算出的地圖指紋相同，已經建好的資產可以直接用。重建的話會多存 `u_sites`。

詳細說明見 [`car_overtake/README.md`](20261210_car/f1tenth-main/src/car_overtake/README.md) 和 [`overtaking_ros2/README.md`](20261210_car/f1tenth-main/src/overtaking_ros2/README.md)。

### 2. GUI「⑨ 超車」：錄製 ros bag

- `ros2 bag record` 會把超車相關 topic 錄到 `<工作區上一層>/bags/overtake_<日期_時間>/`：
  - 決策輸入、5 條候選、決策結果
  - `/drive`、雙車通訊
  - `/tf`、`/scan`
- 畫面會顯示錄製時間和檔案大小。磁碟剩不到 1 GB 就不會開始錄。
- 可以勾選「跟超車系統一起開始 / 結束」。
- 按「停止」、「全部關閉」或關閉視窗都會正常收尾。按緊急停止**不會**中斷錄製。

### 3. GUI：檔案固定路徑、目前地圖自動帶入

- **固定位置：** 地圖、中心線、錄製路徑、超車資產都放在 `20261210_car/map/`，存檔資料夾不能再改。

  | 檔案 | 位置 |
  |---|---|
  | 定位地圖 | `map/<地圖>.pbstream` |
  | 地圖影像 | `map/<地圖>.pgm`、`.yaml` |
  | 中心線 | `map/<地圖>_centerline.csv`（反轉後是 `_centerline_reversed.csv`） |
  | 錄製路徑 | `map/<地圖>_recorded.csv` |
  | 超車資產 | `map/overtake_maps/<地圖>/v<N>/` |

- **視窗上方「目前地圖」：**
  - 選一次，④ 路徑、⑤ 自走、⑨ 超車就會一起帶入那張地圖的檔案。
  - 旁邊用 ✔/✘ 顯示 .pbstream、.yaml、路徑 CSV、超車資產缺哪個。
  - ③ 存完地圖會自動變成目前地圖。
  - 選擇會馬上記住，下次開 GUI 沿用。
- **⑨ 超車資產自動選：**
  - 優先選這張地圖上次手動選的版本，其次是最新建的。
  - 目前地圖沒有資產時不會拿別張地圖的去跑，會提示你建立。
- **⑨「🛠 用目前地圖建立超車資產」：**
  - 不用再開終端打 `build_overtake_map`，建完自動選取新版本。
  - 路徑 CSV 的前兩點決定行駛方向，方向反了要先在 ⑤ 反轉再建。

新地圖的流程：③ 存地圖 → ④ 生成中心線 → ⑤ 確認方向 → ⑨ 建立超車資產 → 啟動。過程中不用選任何檔案。

### 4. 兩台車都可以雙擊圖示開 GUI

- 所有 `.sh` 在 git 裡都標成可執行，之前從 Windows 上傳時這個權限掉了。
- 前車新增啟動器原始碼 `src/car_console/launcher/launcher.c`，作法跟後車一樣。
- 前車的 `start_console.sh` 補上後車 `start_gui.sh` 已經有的兩項處理。少了它們，雙擊開啟時會跑到錯的 ROS 網路，出錯也看不到訊息：
  - 從 `~/.bashrc` 讀 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY`、`RMW_IMPLEMENTATION`。
  - 沒有終端時，輸出寫到 `~/.cache/car_console.log`。

### 修改的檔案

| 套件 | 檔案 |
|---|---|
| `car_gui` | `car_gui/main.py`、`car_gui/overtake_tab.py`、`README.md` |
| `car_overtake` | `car_overtake/decision_node.py`、`car_overtake/path_generation_node.py`、`launch/overtake.launch.py`、`README.md` |
| `f1tenth_overtaking_core` | 整包換成 overtake 版。新增 `fast_cost_selector_v1.py`、`fast_cost_v1.py`、`fast_cost_summary_adapter_v1.py`、`fast_rollout.py`、`native_option_summary_v1.py`、`reference_lookup.py`、`runtime.py`、`test/check_upstream_parity.py`，其餘核心檔案一併更新 |
| `overtaking_ros2` | `overtaking_decision.py`、`path_generation.py`、`planning.py`、`relative_state.py`、`launch/vehicle.launch.py`、內建地圖 `maps/*/v1`、`README.md` |
| `overtaking_msgs` | `msg/VehicleState.msg` |
| 前車 `20261210_f1_oldcar` | `start_console.sh`、`src/car_console/launcher/launcher.c`（新增）、`.gitignore`、`README.md` |

## 部署到車上

```bash
cd 20261210_car/f1tenth-main
colcon build --symlink-install --packages-up-to car_overtake car_gui
./start_gui.sh
```

`overtaking_msgs` 改過，所以第一次要重新建置。之後只改 Python 的話，因為用了 `--symlink-install`，重開 GUI 就會生效。

### 雙擊圖示開 GUI（兩台車）

兩台車都有一個小啟動器 `F1TENTH控制台`，雙擊就會執行旁邊的啟動腳本：

| 車 | 啟動器位置 | 執行的腳本 | 沒有終端時的記錄檔 |
|---|---|---|---|
| 後車 yahboom | `20261210_car/F1TENTH控制台` | `f1tenth-main/start_gui.sh` | `~/.cache/car_gui.log` |
| 前車 chanky | `20261210_f1_oldcar/F1TENTH控制台` | `start_console.sh` | `~/.cache/car_console.log` |

- 兩個腳本都會從 `~/.bashrc` 讀 `ROS_DOMAIN_ID` 等設定。
- 第一次使用都會自動編譯。
- 啟動器用的是相對路徑，資料夾搬到哪裡都能用。

啟動器是 aarch64 執行檔，`.gitignore` 排除了它，所以從 GitHub 抓下來後要在各自的 Jetson 上編譯一次：

```bash
# 後車 yahboom
cd 20261210_car
gcc -O2 -o "F1TENTH控制台" f1tenth-main/src/car_gui/launcher/launcher.c
chmod +x f1tenth-main/start_gui.sh       # git clone 會保留執行權限；用 zip 或從 Windows 複製的要補

# 前車 chanky
cd 20261210_f1_oldcar
gcc -O2 -o "F1TENTH控制台" src/car_console/launcher/launcher.c
chmod +x start_console.sh
```

接著在檔案管理員雙擊 `F1TENTH控制台` 就能開。點了沒反應的話，看上表的記錄檔。

後車的 `start_gui.sh` 只有在「完全沒建置過」時才會建置 `car_gui`。這次 `overtaking_msgs` 有改，所以第一次還是要先跑上面的 `colcon build`。

## 已知問題（尚未修改）

2026-12-13 做了離線模擬：11 張地圖 × 前車 0.3/0.4/0.5 m/s × 2 個種子，每回合 90 秒，共 132 回合。

| | 舊版 | 現行版（加權成本） |
|---|---|---|
| 超車成功 | 10 次 | 4 次 |
| 有碰撞的回合 | 10 | 14 |
| 選路時間 | 6.3 ms | 0.7 ms |

- **主因：** 所有候選路徑都被判定不安全時，決策會輸出 STOP，車會停在原地。前車不讓路，繞一圈回來就從後面撞上。
- **兩種常見的卡住情形：**
  - 超車途中偏到旁邊後，中心線被判定「超出追蹤範圍」，兩側又離牆太近，結果卡在旁邊。
  - 有些地圖的中心線本身超過平滑度限制，車在起點就停住。
- **建議（尚未修改）：**
  1. 實車前先檢查中心線平滑度。
  2. 沒路時改成慢慢回中心線，不要原地停車。

以上都是模擬結果，**還沒在實車上驗證**。GUI 的修改只在 Windows 用假 ROS 測過預選邏輯。
