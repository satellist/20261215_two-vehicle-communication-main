# car_console：車輛控制台 GUI

一個視窗完成：啟動感測器 → 用共用地圖定位（車子放在賽道任何位置）→ 雙車通訊。

```bash
cd <工作區>            # 例如 ~/newf1_ws
./start_console.sh     # 第一次會自動編譯；改過程式後用 ./start_console.sh --build
```

用 SSH 時要 `ssh -X 使用者@車子IP` 才開得了視窗（見下方「用 SSH」）。

## 它做什麼、不做什麼

GUI **只啟動 / 停止既有的程式並顯示狀態**，指令跟 `docs/OPERATIONS.md` 寫的一樣：

| 按鈕 | 實際執行 |
|---|---|
| 感測器 | `ros2 launch my_robot_bringup robot.launch.py [vesc_port:=…]` |
| 定位 | `ros2 launch my_cartographer_config frozen_map.launch.py pbstream:=…` |
| 自動找位置 | `ros2 run car_relocalize relocalize --map …` |
| 車速估計 | `ros2 launch vehicle_state_estimator cartographer_velocity.launch.py` |
| 通訊 | `ros2 launch car_v2v v2v.launch.py map_file:=… centerline_csv:=… speed_to_erpm_gain:=…` |

- **沒有改任何控制程式**（`car_control`、`drive_to_vesc_bridge`、Pure Pursuit、`joy_to_vesc.py`、lua 設定都沒動），
  GUI 也不會啟動它們、不會讓車子動。自走 / 搖桿照原本的方式在終端機啟動。
- GUI 唯一會發布的指令是右上角「緊急停止」：連續 2 秒送 `/commands/motor/speed = 0`。
  如果有別的程式還在發馬達指令，它會警告，但停不掉那個程式（要到它的終端按 Ctrl+C）。

## 操作流程

**第一次（還沒有地圖）**

1. 「① 啟動與定位」→ 選 VESC 埠 → 啟動「感測器」，等上方 VESC / 雷達 / IMU 變綠。
2. 「② 雙車通訊」→ 填這台車的 ERPM 換算值 → 啟動「通訊」，等「對方：在線」。
3. 請另一台車按「傳地圖給對方」。進度條跑完（1 MB 約 2 分鐘，兩台都要靜止）。
4. 按「改用剛收到的地圖（重新定位）」。它會自動：載入地圖 → 找出車子位置 → 帶著地圖指紋重開通訊。
5. 看到「✔ Cartographer 目前位置 …」和「✔ 兩台是同一份地圖」就完成了。

**之後每次**：啟動感測器 → 按「一鍵：定位 + 自動找位置 + 通訊」。地圖會記住上次選的。

**找位置沒有套用時**（⚠ / ✘）：賽道有長得很像的地方，或車子周圍跟地圖差很多。
把車子換個位置 / 方向再按「自動找位置」，或看下方列出的候選，用「候選 N → 改用這個候選」。

## 畫面

- 左邊地圖：橘色 = 這台車，青色 = 對方，紅點 = 雷達（要貼齊黑色的牆），藍線 = 中心線。
- 上方徽章：VESC、雷達、IMU、定位、雙車、地圖是否一致。
- 「本車車速」往前開時要是**正的**。是負的就把 ERPM 換算值改成負值再重開通訊。

## 用 SSH

```bash
ssh -X 使用者@車子IP        # 筆電是 Linux / WSL2（Windows 11）/ macOS + XQuartz
cd <工作區> && ./start_console.sh
```

- 視窗會顯示在筆電上，車上不用接螢幕。畫面更新會比較慢，功能一樣。
- 關掉 GUI（或 SSH 斷線）會把它啟動的程式一起停止。要長時間跑、不想被斷線影響，用不需要畫面的做法：
  `ros2 launch car_relocalize use_map.launch.py speed_to_erpm_gain:=<值>`（建議在 `tmux` 裡跑）。

## 需要的東西

`python3-pyqt5`、`python3-numpy`、`pyserial`（`pip3 install --user pyserial`）、使用者在 `dialout` 群組、
已燒好韌體的 ESP32-C3（`src/car_v2v/setup_car.sh` 可以檢查）。
