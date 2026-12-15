# car_relocalize：不需要 GUI 的全域重定位

車子放在賽道**任何位置、任何方向**，執行一次就在共用地圖上開始定位。兩台車都能用，
不需要改各車原本的 `my_cartographer_config`。

核心演算法就是 GUI「⑤ 自走 → 自動找位置」用的那一套（`core.py`，從 `car_gui/relocalize.py` 搬過來）：
拿一幀雷達跟整張地圖（`.yaml` / `.pgm`）比對，約 1 秒。

## 用法

### 一個指令：定位 + 雙車通訊（給沒有 GUI 的車）

先開自己車上的雷達、VESC、固定 TF（`ros2 launch my_robot_bringup robot.launch.py …`），然後：

```bash
ros2 launch car_relocalize use_map.launch.py speed_to_erpm_gain:=4614.0
```

- 地圖：預設用 `~/maps/v2v_received/` 裡**最新收到的地圖包**（對方用 ESP32 傳來的）。
  要指定就加 `map:=/path/to/map.pbstream`（旁邊要有同名的 `.yaml` / `.pgm`）。
- 會啟動 Cartographer 純定位（這台車自己的 `frozen_map.launch.py` 或 `localization.launch.py`）、
  `v2v_bridge`（帶地圖指紋和同一包裡的中心線）、然後自動找位置。
- `speed_to_erpm_gain` 是這台車自己的 ERPM 換算值。`start_v2v:=false` 可以不開通訊。

### 只找位置（Cartographer 已經在跑）

```bash
ros2 run car_relocalize relocalize                    # 最新收到的地圖包
ros2 run car_relocalize relocalize --map map.yaml     # 指定地圖
ros2 run car_relocalize relocalize --dry-run          # 只看結果，不送給 Cartographer
ros2 run car_relocalize relocalize --pick 2           # 有歧義時選第 2 個候選
```

輸出範例：

```
比對完成（0.9 秒）：分數 0.96（第二名 0.67）
  候選 1: (0.96, -0.15) -73°  分數 0.96
追蹤座標 imu（base_link→imu = -0.100, 0.000, 0.0°）；地圖軌跡 0 的起點 = (-0.004, -0.013, 0.4°)
已開始新的定位軌跡 1
✔ Cartographer 目前位置 (0.96, -0.14, -73°)，雷達吻合度 0.95，跟找到的位置差 0.01 m / 0°
```

結束碼：0 = 已定位；2 = 有歧義或分數太低，**沒有套用**；1 = 其他錯誤。

## 什麼時候不會自動套用

- **有歧義**：第二名的分數 ≥ 第一名的 90%（賽道有長得很像的地方，例如對稱的直道）。
  把車子換個位置或方向再試，或看候選清單用 `--pick N`。
- **分數太低**（< 0.55）：車子不在地圖範圍、地圖選錯、周圍有很多地圖上沒有的東西。
- `--force` 可以強制套用第一名，但套用後一定要看最後一行的檢查結果。

寧可說「不確定」也不給錯的位置：位置錯了，送給對方的座標就是錯的，超車會撞。

## 它幫你處理的座標換算

Cartographer 的 `/start_trajectory` 要的不是「車身在地圖上的位置」，而是
「追蹤座標（lua 的 `tracking_frame`）相對於地圖軌跡第一個節點」的位置：

    initial_pose = inverse(T_map_第一個節點) ∘ T_map_base ∘ T_base_tracking

- 我們這台 `tracking_frame = base_link`；另一台是 `imu`（車身後方 0.1 m）。工具會自己讀 lua 和 TF。
- 第一個節點的位置用 `/trajectory_query` 查。

## 測試（不需要車）

```bash
python3 -m pytest -q -s test          # 兩張地圖 × 兩種雷達規格 × 隨機位置；要先 source install/setup.bash
```

用真的 Cartographer 測整個流程：`tools/fake_lidar.py` 會把一台假車放在地圖上的隨機位置，發布它看到的
`/scan`（和 IMU）。2026-12-03 用**另一台車的設定檔**（IMU 追蹤、240°／5 m 雷達）在我們的地圖上測過，
定位結果跟真正位置差約 1 cm。

## 還沒驗證的

- **另一台車的實機**：它的雷達型號、雷達 TF（目前 0.11 m，未校正）、IMU 安裝角度。
  雷達 TF 不準的話，定位出來的車身位置會整個偏掉，重定位救不了這個。
- 賽道上有另一台車或人擋住雷達時的成功率。
