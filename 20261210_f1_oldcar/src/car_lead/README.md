# car_lead

前車（被超車的那台）沿中心線自走的安全仲裁與雙車協調。完整說明見工作區根目錄的
`前車自走_雙車超車_說明.md`。

| 檔案 | 內容 |
|---|---|
| `car_lead/policy.py` | 速度策略、加減速限制、雷達前方距離（純 Python，不需要 ROS） |
| `car_lead/lead_supervisor.py` | 節點：啟用開關（`/lead/enable`）、安全檢查、`/lead/drive` → `/drive`、`/v2v/ego_state`、`/lead/status` |
| `car_lead/lead_bridge.py` | 節點：繼承 `car_control` 的 `drive_to_vesc_bridge`，加上 ROS 參數和看門狗 |
| `launch/lead.launch.py` | 上面兩個節點 + `car_control` 原本的 `pure_pursuit_tf`（輸出 remap 到 `/lead/drive`） |
| `test/test_policy.py` | `python3 -m pytest -q test` |
| `test/sim_check.py` | 不動到車子的整合檢查（假定位 + 假雷達，獨立的 ROS_DOMAIN_ID）：`python3 test/sim_check.py` |

```bash
ros2 launch car_lead lead.launch.py centerline_csv:=/path/to/centerline.csv speed_to_erpm_gain:=4614.0
ros2 topic pub -r 5 /lead/enable std_msgs/msg/Bool "{data: true}"     # 持續送才會走，Ctrl+C 就停
```

不要跟 `car_control` 原本的 `drive_to_vesc_bridge` 或另一個 `pure_pursuit_tf` 同時開。
