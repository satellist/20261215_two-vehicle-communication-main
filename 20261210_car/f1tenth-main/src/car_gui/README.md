# car_gui — F1TENTH 控制台

一個視窗管理整台車，不用再開一堆終端。

```bash
cd f1tenth-main
./start_gui.sh          # 第一次會自動 colcon build car_gui
```

| 分頁 | 功能 | 背後執行的指令 |
|---|---|---|
| ① 硬體 | VESC 底盤、雷達 + TF、IMU relay、RViz2 | `ros2 launch vesc_driver vesc_driver_node.launch.py`、`ros2 launch my_robot_bringup robot.launch.py`、`src/imu_relay.py`、`rviz2` |
| ② 搖控 | 實體搖桿、鍵盤 / 螢幕按鈕搖操 | `src/joy_to_vesc.py`；鍵盤由 GUI 直接發 `/commands/servo/position`、`/commands/motor/speed` |
| ③ 建圖 | Cartographer 建圖、存檔 | `cartographer.launch.py` → `/finish_trajectory` → `/write_state` (.pbstream)，GUI 自己把 `/map` 存成 .pgm/.yaml |
| ④ 路徑 | 地圖 → 中心線、開車錄製路徑 | `generate_centerline`、`waypoint_logger_tf` |
| ⑤ 自走 | 純定位 + Pure Pursuit | `localization.launch.py map:=…`、`drive_to_vesc_bridge`、`pure_pursuit_tf -r /ackermann_cmd:=/drive` |

- 右邊即時顯示 `/map`、車子位置 (TF map→base_link)、雷達點、路徑 CSV。
- 上方狀態：VESC 電壓、雷達 Hz、定位、目前模式。
- **Esc / 紅色按鈕 = 緊急停止**：停自走與搖桿，連續送 servo 置中 + ERPM 0。
- 停止任何程式 = 送 Ctrl+C（節點會先送停車），沒反應才 SIGTERM / SIGKILL。
- 每個程式的輸出都在下方「輸出訊息」，可用下拉選單篩選。
- **開啟時自動清理殘留 ROS 節點**：不是 GUI 開的 `ros2 launch` / `ros2 run`（例如舊終端留下的 vesc_driver、urg_node、cartographer）會先被關掉（送 Ctrl+C），避免互搶序列埠。可在「① 硬體」關閉此功能或手動按「立即清理」。另一個控制台視窗開著時會略過。
- 路徑與參數會記住（~/.config/car_gui/car_gui.conf）。
- **檔案固定放在 `<工作區上一層>/map/`**，不用自己找：

  | 檔案 | 固定位置 |
  |---|---|
  | 定位地圖 | `map/<地圖>.pbstream` |
  | 中心線用的地圖 | `map/<地圖>.pgm`、`map/<地圖>.yaml` |
  | 中心線 | `map/<地圖>_centerline.csv`（⑤ 反轉後是 `_centerline_reversed.csv`） |
  | 開車錄製的路徑 | `map/<地圖>_recorded.csv` |
  | 超車資產 | `map/overtake_maps/<地圖>/v<N>/` |
  | 雙車收到的地圖 | `map/received/` |

- **視窗上方「目前地圖」**：選一次，④ 路徑、⑤ 自走（.pbstream、路徑 CSV）、⑨ 超車（地圖資產）就會一起換成那張地圖的檔案，右邊顯示 ✔/✘（.pbstream、.yaml、路徑 CSV、超車資產缺哪個）。③ 存完地圖會自動變成目前地圖；在 ④/⑤ 用「瀏覽」選別的 .yaml/.pbstream 也會換目前地圖。選擇會馬上存起來，下次開 GUI 沿用（第一次開會選 map/ 裡最新的地圖）。
- **⑨ 超車資產自動選**：這張地圖上次手動選的 → 這張地圖最新建的；目前地圖沒有資產就不選（不會拿別張地圖的去跑），並提示建立。
- **⑨「🛠 用目前地圖建立超車資產」**：用目前地圖的 .yaml + ⑤ 的路徑 CSV 執行 `ros2 run car_overtake build_overtake_map --out-root map/overtake_maps`，不用開終端；建完自動選取新版本。路徑 CSV 的前兩點決定行駛方向，方向反了先在 ⑤ 按「反轉路徑方向」再建。
- **「⑨ 超車」→「錄製 ros bag」**：`ros2 bag record` 錄超車相關 topic（決策輸入、5 條候選、決策結果、`/drive`、雙車通訊、`/tf`、`/scan`）到 `<工作區上一層>/bags/overtake_<日期_時間>/`，顯示錄製時間與檔案大小；磁碟剩不到 1 GB 不會開始。可勾選「跟超車系統一起開始 / 結束」。按「停止」、「全部關閉」或關視窗都會送 Ctrl+C 正常收尾；緊急停止**不會**中斷錄製。事後用 `ros2 bag info` / `ros2 bag play` 加 RViz2 或 Foxglove 看。

典型流程：
1. 建圖：① 一鍵啟動底盤 + 雷達 → ③ 開始建圖 → ② 搖操開一圈 → ③ 儲存地圖（自動變成「目前地圖」）
2. 中心線：④ 生成中心線（檔案已預填，直接按；完成自動帶入 ⑤）
3. 自走：⑤ 啟動定位 → 確認地圖上車子位置正確 → 開始自走（方向反了會提示反轉）
4. 超車：⑨ 按「建立超車資產」→ 建完自動選取 → 啟動超車系統
