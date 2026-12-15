# F1Tenth Autonomous Racing Platform

This repository contains our ROS 2 F1Tenth vehicle stack for localization, mapping,
trajectory generation, vehicle control, and autonomous-racing experiments. Cartographer uses
the VESC IMU and Hokuyo LiDAR to publish vehicle pose and an occupancy grid for RViz 2.
The latest milestone verified frozen-map loading and offline pose initialization. A static field
scan showed that track changes made the previous map ambiguous, so the two-vehicle design now
uses a shared master map version for each field session.

## 2026-12-10 進度：前車自走與雙車超車（這台 = 前車 chanky）

這台車在雙車超車裡當「前車（被超車的那台）」：沿中心線自走，並把位置、車速、狀態透過 ESP32
送給後車（yahboom，跑 `car_overtake`）。操作步驟、停車條件和參數見
[前車自走_雙車超車_說明.md](前車自走_雙車超車_說明.md)，共用地圖見 [雙車共用地圖_說明.md](雙車共用地圖_說明.md)。
啟動 GUI：`./start_console.sh`（缺 `car_lead` 時會自動編譯）。

**雙擊圖示開 GUI**：在這一層先編譯一次啟動器（執行檔不進 git）：

```bash
gcc -O2 -o "F1TENTH控制台" src/car_console/launcher/launcher.c
chmod +x start_console.sh      # 用 zip 或從 Windows 複製時要補
```

之後在檔案管理員雙擊 `F1TENTH控制台` 就會執行 `start_console.sh`：
- 會從 `~/.bashrc` 讀 `ROS_DOMAIN_ID` 等設定。
- 沒有終端時，輸出記錄在 `~/.cache/car_console.log`。
- 第一次會自動編譯，約 2 分鐘，期間畫面不會有反應。

### 新增 / 修改的程式

| 檔案 | 內容 |
| --- | --- |
| `src/car_lead/`（新套件） | 前車自走的安全仲裁。`policy.py`：速度策略、加減速限制、雷達前方距離（純 Python）。`lead_supervisor.py`：啟用開關 `/lead/enable`（要持續送 True，斷了就停車）、安全檢查、`/lead/drive` → `/drive`、送 `/v2v/ego_state` 和 `/lead/status`。`lead_bridge.py`：繼承 `car_control` 的 drive bridge，加 ROS 參數和看門狗。`launch/lead.launch.py`：上面兩個 + 原本的 `pure_pursuit_tf`（輸出改到 `/lead/drive`）。`test/`：單元測試、不動車的模擬整合檢查 `sim_check.py`、GUI 冒煙測試 |
| `src/car_console/car_console/lead_tab.py`（新） | GUI 分頁「③ 自走（前車）」：啟動 / 停止自走程式、「啟用自走」開關、巡航速度和讓路設定、顯示車頭差 / 離中心線 / 停車原因 |
| `src/car_console/car_console/main.py` | 加入 ③ 分頁。② 通訊：「進階參數」（頻道、隊伍代號、發射功率、車號、頻率、離線判定、定位跳動門檻）、本車送出的位置 / 狀態、對方狀態；通訊改用 `ros2 run car_v2v v2v_bridge --params-file …`。**VESC 埠留空時自動找**（`/dev/sensors/vesc` 或 STM 的 USB 序列埠，會排除 ESP32） |
| `src/car_console/car_console/ros_side.py` | 發布 `/lead/enable`、`/lead/config`；訂閱 `/lead/status` |
| `src/car_console/package.xml`、`start_console.sh` | 依賴 `car_lead`；還沒編過 `car_lead` 時自動編譯 |
| `src/car_v2v/car_v2v/bridge_node.py`、`config/v2v.yaml` | 新參數 `pose_jump_dist`（0.5 m）、`pose_jump_hold`（1 s）：重定位讓位置跳動時，暫停送位置 1 秒（後車會當成沒有對手而停車）。`/v2v/link` 多送 `pose_hold`、`ego_s`、`ego_d`、`ego_v`、`ego_pose_valid` |
| `src/vesc/vesc_driver/params/vesc_config.yaml` | `port` 從 `/dev/ttyACM1` 改成 udev 固定名稱 `/dev/sensors/vesc`。重開機後 `ttyACM1` 變成 ESP32，VESC 驅動因此當掉（Out-of-sync，exit -6） |
| `src/vehicle_state_estimator/vehicle_state_estimator/cartographer_velocity.py` | 修正一啟動就當掉：`self.publishers` 是 rclpy `Node` 的唯讀屬性，改名為 `self.out_pubs` |

車上的系統設定（不在倉庫裡）：用 RustDesk 加 DP 假負載遠端；GNOME 不休眠、不自動鎖定；所有 WiFi 連線的省電已關閉。沒有開自動登入。

### 測試狀態

| 項目 | 結果 |
| --- | --- |
| 單元測試 | chanky 上 39 個全部通過 |
| `src/car_lead/test/sim_check.py`（假定位、假雷達、獨立 `ROS_DOMAIN_ID`，不動車） | 20/20 PASS |
| GUI | 三個分頁在實車視窗正常開啟 |
| 感測器（VESC 埠修正後） | VESC 約 12 V、雷達 10 Hz、IMU 50 Hz |
| 定位 | 自動找位置成功，雷達吻合度 0.99 |
| 雙車通訊 | 連線約 -69 到 -77 dBm，地圖一致 |
| 實車自走 | **還沒跑成功**。第一次 Pure Pursuit 沒輸出（車頭差 -169°，車子擺反或定位翻轉）；之後被「偏離中心線 0.61 m，超過上限 0.5 m」擋下，這是安全檢查正常動作 |
| 架高測試（轉向方向、速度正負） | 還沒做 |
| 雙車超車 | 還沒做 |

### 已知問題 / 待辦

1. **連按「自動找位置」後 Cartographer 會當掉。** 12/10 18:51，結束第 8 條定位軌跡時 abort（exit -6），之後「自動找位置」就會顯示「服務 `/get_trajectory_states` 不存在」。原因還沒確定。處理方式：① 的「定位」按「停止」再按「啟動」，等約 10 秒，再按一次「自動找位置」。
2. **Cartographer 死掉時，GUI 的「定位」仍是綠燈。** GUI 只看整個 launch 程序，裡面另一個節點還活著。要以上方狀態列為準：顯示「定位 過期」就是定位停了。待改：偵測 `cartographer_node` 是否存活。
3. 第一次實車自走先用巡航 0.5 m/s、上限 0.6 m/s（目前設定 1.5 / 1.85 太快）。車子放在藍色中心線上、車頭朝箭頭方向，再啟用自走。
4. 路徑方向固定，沒有「反方向跑」的選項。
5. 後車（yahboom）的超車 GUI ⑨ 要填前車的車寬、車長、「定位點 → 車身中心」距離。需要先量 chanky 的實際尺寸，以及 `base_link` 到車身中心的距離。
6. 以上修改都還沒 commit。

## LiDAR-IMU localization

- VESC IMU published as `sensor_msgs/msg/Imu` on `/sensors/imu/raw` at approximately 50 Hz.
- Hokuyo LiDAR published as `sensor_msgs/msg/LaserScan` on `/scan` at approximately 10 Hz.
- Static transforms connect `base_link` to the `imu` and `laser` sensor frames.
- Cartographer consumes both sensor streams and publishes `map -> odom -> base_link` TF (the composed transform gives vehicle pose).
- The occupancy grid is published on `/map` at 1 Hz for real-time RViz 2 visualization.
- VESC acceleration and angular velocity are converted to ROS-standard units: m/s^2 and rad/s.
- VESC odometry applies a configurable `speed_deadband` of `0.05 m/s`; set it to `0.0` for low-speed comparison runs.
- The VESC launch file accepts a `port` override so the vehicle can use a stable `/dev/serial/by-id/...` device path.

The implementation details and validation results are documented in
[LiDAR-IMU Cartographer integration](docs/IMU_LIDAR_CARTOGRAPHER.md).

## Expected system architecture

![Expected ROS 2 architecture for the F1Tenth vehicle](docs/assets/f1tenth-architecture.png)

The diagram shows the intended end-to-end architecture, from LiDAR-based mapping and
waypoint generation to pure pursuit, overtaking decisions, VESC control, and the physical car.
The current sensor, localization, low-speed odometry, USB-identification, and
Cartographer-derived motion-estimation changes were validated on the physical vehicle under
Linux. The current estimator also projects map-frame velocity onto the vehicle body axis to
publish signed forward speed. Higher-level autonomous behavior and synchronized VESC
calibration/fusion remain the next stage.

On November 6, a debug test traced the distant Pure Pursuit target to a centerline from a
different mapping session. On November 13, the team confirmed the centerline and localized
pose used the same map origin and orientation and overlaid the same track region. The
[map workflow](docs/OPERATIONS.md#5-save-a-same-session-map) ties saved map files and
centerline generation to the state used for localization. Closed-loop driving validation
remains pending. The [November 13 technical note](docs/research/2026-11-13-research-journal.md)
records the preliminary design for sharing localization and speed between two vehicles.

One vehicle creates the master map for a field session. Both vehicles use the same map version
and frozen PBStream to establish their common `map` frame. The PGM/YAML pair and centerline
come from that same state. See the [field mapping procedure](docs/OPERATIONS.md#prepare-the-field-master-map)
and [frozen-map launch and pose initialization](docs/OPERATIONS.md#load-and-check-a-frozen-map).

### Localization data flow

```mermaid
flowchart LR
    USB[VESC USB device] --> DRIVER[vesc_driver_node]
    DRIVER -->|/sensors/imu/raw| CARTO[Cartographer]
    DRIVER -->|/sensors/core| ODOM[Optional vesc_to_odom_node]
    HOKUYO[One urg_node_driver] -->|/scan| CARTO
    TF[Static TF: base_link to imu/laser] --> CARTO
    ODOM -->|/vesc/odom, publish_tf=false| COMPARE[Velocity comparison]
    CARTO -->|map to base_link pose| STATE[vehicle_state_estimator]
    STATE -->|speed, vx, vy, direction, heading, forward speed| MOTION[Motion topics]
    CARTO -->|/map| RVIZ[RViz 2]
    CARTO -->|map to odom to base_link TF| RVIZ
```

### Runtime ownership and configuration

| Component | Current responsibility |
| --- | --- |
| `vesc_driver_node` | Started by `robot.launch.py` by default; opens the configured VESC USB device and publishes `/sensors/core` and ROS-unit IMU data on `/sensors/imu/raw` |
| `urg_node_driver` | Runs once through `robot.launch.py` and publishes `/scan` at approximately 10 Hz |
| Static TF publishers | Publish `base_link -> imu` and `base_link -> laser` |
| Cartographer | Consumes `/scan` and `/sensors/imu/raw` and owns the dynamic `map -> odom -> base_link` transform |
| `cartographer_velocity` | Differentiates `map -> base_link` over a 1.0 s window and publishes speed, map-frame velocity components, movement direction, heading, and signed forward speed |
| `vesc_to_odom_node` | Optional comparison source; uses configurable `speed_deadband` and must run with `publish_tf:=false` beside Cartographer |

### Two-vehicle communication

The two Jetsons exchange vehicle state through USB-connected ESP32-C3 boards using
ESP-NOW. Each Jetson runs its own ROS graph on a distinct `ROS_DOMAIN_ID`. The
`v2v_bridge` reads the local `map -> base_link` pose and optional wheel odometry,
projects the pose onto a shared centerline, and publishes the received vehicle state
and link health under `/v2v/*`. Start the bridge separately when running two-vehicle
experiments. Overtaking decisions and actuation remain outside this bridge.

See [V2V bringup and validation](docs/OPERATIONS.md#8-bring-up-two-vehicle-communication).

## Repository layout

| Path | Purpose |
| --- | --- |
| `src/vesc` | VESC driver, messages, and Ackermann bridge |
| `src/my_robot_bringup` | Configurable VESC and Hokuyo launch and static sensor transforms |
| `src/my_cartographer_config` | Cartographer mapping and frozen-map launches, 2D configurations, and offline pose initialization |
| `src/vehicle_state_estimator` | Cartographer pose-derived speed, velocity components, movement direction, heading, and signed forward speed |
| `src/car_control` | Drive bridge, waypoint logging, and pure pursuit |
| `src/car_v2v` | Pinned upstream ROS 2 bridge, ESP32-C3 firmware, and link test |
| `src/car_relocalize` | Global relocalization on a frozen map (GUI「自動找位置」) |
| `src/car_lead` | Lead-car autonomous driving: safety supervisor, drive bridge, and launch |
| `src/car_console` | PyQt operator console (`./start_console.sh`): sensors, localization, V2V, lead driving |
| `src/map_to_centerline` | Centerline extraction from a saved map |
| `docs/OPERATIONS.md` | Build, launch, validation, mapping, and driving commands |
| `docs/IMU_LIDAR_CARTOGRAPHER.md` | Sensor-fusion changes, rationale, results, and limits |
| `docs/research` | Weekly research journals, original PDFs, and code-diff archive |

## Requirements

- Ubuntu with ROS 2 Humble
- Cartographer ROS
- Hokuyo `urg_node`
- `tf2_ros`, `sensor_msgs`, `nav2_map_server`, and RViz 2
- For V2V, one ESP32-C3 with compatible firmware per vehicle, plus PySerial and NumPy
- A configured VESC and Hokuyo LiDAR connected to the F1Tenth vehicle

## Build

```bash
cd ~/newf1_ws
git submodule update --init --recursive
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## Quick start

Use separate terminals for the main processes:

```bash
# Terminal 1: VESC, LiDAR, and sensor transforms
VESC_PORT='/dev/serial/by-id/<verified-vesc-id>'
ros2 launch my_robot_bringup robot.launch.py vesc_port:="$VESC_PORT"

# Terminal 2: LiDAR-IMU Cartographer
ros2 launch my_cartographer_config cartographer.launch.py

# Terminal 3: Cartographer-derived vehicle motion
ros2 launch vehicle_state_estimator cartographer_velocity.launch.py
```

The estimator publishes `/cartographer_velocity/speed`, `/vx`, `/vy`,
`/movement_direction`, `/heading`, and `/forward_speed`. Its validated defaults are a
`1.0 s` pose-history window and a `0.005 m/s` deadband. `forward_speed` is the map-frame
velocity projected onto the vehicle heading, so forward and reverse motion have opposite signs.

If `vesc_port` is omitted or empty, the driver keeps the YAML-configured port (currently the
udev name `/dev/sensors/vesc`; the console GUI also auto-detects it when the field is blank). Find the stable device name with `ls -l /dev/serial/by-id/` and verify it
before launch. If starting the driver separately, pass `start_vesc:=false` to robot bringup;
do not run two VESC drivers against the same device.

For a wheel-speed odometry comparison beside Cartographer, run:

```bash
ros2 run vesc_ackermann vesc_to_odom_node --ros-args \
  --params-file vesc_odom_calibrated.yaml \
  -p speed_deadband:=0.05 \
  -p publish_tf:=false \
  -p use_servo_cmd_to_calc_angular_velocity:=false \
  -r odom:=/vesc/odom
```

The parameter file must contain the measured `speed_to_erpm_gain` and
`speed_to_erpm_offset`. Use `speed_deadband:=0.0` only for the low-speed comparison run. Keeping
`publish_tf:=false` prevents the comparison node from competing with Cartographer for the
`odom -> base_link` transform.

Before each command, run `source ~/newf1_ws/install/setup.bash`. Do not start a second
`urg_node` manually while `robot.launch.py` is running; duplicate drivers caused the LiDAR
rate to fall from approximately 10 Hz to an intermittent 0.06-0.17 Hz during testing.

See [Vehicle operations](docs/OPERATIONS.md) for SSH setup, ROS domain configuration,
RViz checks, map saving, centerline generation, teleoperation, and pure pursuit.

## Validation snapshot

| Signal | Observed rate | Status |
| --- | ---: | --- |
| VESC IMU | 49.993-50.001 Hz | Stable |
| Hokuyo LiDAR | 10.002-10.005 Hz | Stable after duplicate driver removal |
| Occupancy grid `/map` | 1.000 Hz | Stable |
| Cartographer-derived speed | 0.426-0.726 m/s for the reported moving samples in the powered test | Responsive during remote-controlled driving |
| Direction-heading agreement | Within +/-10 degrees for 13 of 15 displayed powered-test samples | Internally consistent; no external ground truth |
| Signed forward speed | Approximately +0.29 and -0.33 m/s during manual forward/reverse checks | Forward and reverse signs verified |
| VESC comparison | VESC about -0.158 to -0.295 m/s while Cartographer forward speed was positive | Sign mismatch identified; comparison not synchronized |

Cartographer was observed subscribing to both `/scan` and `/sensors/imu/raw`, while the
`map -> base_link` transform updated continuously. The documented sensor, TF, frequency,
deadband, USB-port, and pose-derived motion changes were validated on the vehicle under Linux.
The powered test establishes functional, real-time consistency, not absolute accuracy: no
independent ground truth was recorded. Synchronized comparison, forward-sign alignment, and
calibration of the provisional VESC gain `4614.0` remain next-stage work.

In the November 6 investigation, IMU and LiDAR returned at approximately 49.99 Hz and 9.97 Hz.
The November 13 single-vehicle check confirmed normal sensor and localization operation and
corrected centerline alignment. The report records a qualitative overlay check and leaves
quantitative localization accuracy and controller performance for future tests.

On November 20, the vehicle sustained approximately 10 Hz LiDAR and 50 Hz IMU streams,
updated Cartographer submaps and published live `map -> base_link`. The laboratory occupancy
grid measured 95 × 181 cells at 0.05 m per cell, with origin near `(-1.40, -4.30)` m. This
verified the mapping pipeline. The final master map will be recorded in a fresh field session.

On November 27, the historical map loaded as frozen trajectory 0 with 1,011 nodes and no
active trajectory. The 239 × 240 grid was published at 0.05 m per cell. In a separate field
recording, 232 of 546 persistent LiDAR endpoints fell in areas unknown to the older map and
two candidate poses remained 2.85 m apart. Real-data relocalization, a complete map for the
changed layout and two-vehicle validation remain pending. See the [November 27 technical note](docs/research/2026-11-27-research-journal.md).

## Research record

Research Journal files follow one naming rule: `YYYY-MM-DD-research-journal.{md,pdf}`.
PDF names use the journal's report date. Repository Markdown notes and code-diff snapshots retain
their original record dates when they were prepared later in the same weekly cycle.

| Report date | Research Journal | Code diff | Main focus |
| :--- | :--- | :--- | :--- |
| **2026-10-01** | [PDF](docs/research/2026-10-01-research-journal.pdf) | [Integration patch](docs/research/2026-10-04-integration-code-diff.patch) | Initial VESC IMU and LiDAR-Cartographer integration |
| **2026-10-08** | [PDF](docs/research/2026-10-08-research-journal.pdf) · [Technical note (Oct 10)](docs/research/2026-10-10-research-journal.md) | [Patch (Oct 10)](docs/research/2026-10-10-code-diff.patch) | VESC telemetry, low-speed odometry visibility, and the calibration plan |
| **2026-10-15** | [PDF](docs/research/2026-10-15-research-journal.pdf) · [Technical note](docs/research/2026-10-15-research-journal.md) | [Patch](docs/research/2026-10-15-code-diff.patch) | Cartographer motion estimator and low-speed filter tuning |
| **2026-10-23** | [PDF](docs/research/2026-10-23-research-journal.pdf) · [Technical note](docs/research/2026-10-23-research-journal.md) | [Patch](docs/research/2026-10-23-code-diff.patch) | Powered validation, signed forward speed, and the VESC calibration plan |
| **2026-11-06** | [PDF](docs/research/2026-11-06-research-journal.pdf) · [Technical note](docs/research/2026-11-06-research-journal.md) | [Patch](docs/research/2026-11-06-code-diff.patch) | Centerline recovery, localization, and map-coordinate alignment |
| **2026-11-13** | [PDF](docs/research/2026-11-13-research-journal.pdf) · [Technical note](docs/research/2026-11-13-research-journal.md) | — | Centerline and localization synchronization; two-vehicle state-sharing plan |
| **2026-11-20** | [PDF](docs/research/2026-11-20-research-journal.pdf) · [Technical note](docs/research/2026-11-20-research-journal.md) | — | Vehicle mapping checks and preparation for a shared master map |
| **2026-11-27** | [PDF](docs/research/2026-11-27-research-journal.pdf) · [Technical note](docs/research/2026-11-27-research-journal.md) | [Patch](docs/research/2026-11-27-code-diff.patch) | Frozen-map relocalization, offline pose initialization, and versioned field maps |

See the [research archive index](docs/research/README.md) for the naming convention and the
complete record list.

## Contributors

Developed by the F1Tenth project team. LiDAR-IMU integration, Cartographer configuration,
validation, and repository documentation were prepared by Yiming Lu.
