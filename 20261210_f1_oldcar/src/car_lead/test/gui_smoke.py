#!/usr/bin/env python3
"""GUI 能不能開起來的檢查（不顯示視窗、不啟動任何程式）：
    python3 -u src/car_lead/test/gui_smoke.py [存圖的資料夾]
有給資料夾時，會把三個分頁各存一張 PNG（car_console_tab1.png ~ 3.png）。
"""
import json
import os
import sys

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
os.environ['ROS_DOMAIN_ID'] = os.environ.get('SIM_DOMAIN_ID', '77')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

from PyQt5.QtCore import QTimer  # noqa: E402
from PyQt5.QtWidgets import QApplication  # noqa: E402

import car_console.main as m  # noqa: E402

app = QApplication(sys.argv)
w = m.Console()
w.show()
lt = w.lead_tab
print('分頁：', [w.findChild(m.QTabWidget).tabText(i) for i in range(3)])
print('v2v.yaml：', w.v2v_yaml, '進階參數：', {k: s.value() for k, s in w.v2v_adv.items()})
print('自走參數：', json.dumps(lt.values(), ensure_ascii=False))
print('即時設定：', sorted(lt.live_config()))
fake = {'enabled': True, 'mode': 'yield', 'mode_zh': '讓路降速', 'reason': '對方超車中', 'cmd_speed': 0.35,
        'cmd_steer': -0.02, 'v_meas': 0.34, 'v_tf': 0.33, 's': 3.2, 'd': 0.03, 'track_len': 17.4,
        'heading_err_deg': 2, 'pose_age': 0.03, 'front': 1.8, 'drive_fresh': True, 'peer_alive': True,
        'map_match': True, 'peer_state': 3, 'gap': -0.8, 'ego_state': 2}
lt.update_status(None)
lt.update_status(fake)
lt.update_status(dict(fake, mode='blocked', mode_zh='安全停車', reason='正前方 0.2 m 有障礙', v_meas=-0.3,
                      s=None, d=None, front=None, peer_alive=False))
print('狀態列：', lt.st['mode'].text()[:80])
link = {'peer_alive': True, 'rssi': -48, 'usb_connected': True, 'my_id': 12, 'my_mac': 'aa:bb', 'channel': 1,
        'peer_id': 34, 'peer_mac': 'cc:dd', 'rx_gap_max_ms': 40, 'rx_hz': 30, 'loss_pct': 0, 'rtt_ms': 4,
        'speed_src': 'core', 'ego_pose_valid': True, 'ego_s': 1.0, 'ego_d': 0.02, 'ego_v': 0.4,
        'pose_hold': False, 'ego_state': 'YIELDING', 'map_id': 'abcd', 'map_file': '/x/y.pbstream'}
opp = {'map_id': 'abcd', 'cl_match': True, 'map_match': True, 'state': 3, 'x': 1.0, 'y': 2.0, 'yaw': 0.3,
       'pose_valid': True, 'v': 0.8, 'speed_valid': True, 's': 2.0, 'lap': 1, 'gap': -0.8, 'track_valid': True,
       'age_ms': 12}
w._update_v2v(link, opp)
w._update_v2v(dict(link, pose_hold=True), None)
w._update_v2v(None, None)
w._update_v2v(link, opp)
print('通訊分頁：', w.link['ego'].text()[-40:], '|', w.link['state'].text()[:10], '|', w.opp['state'].text()[-20:])
w._tick()
if len(sys.argv) > 1:
    tabs = w.findChild(m.QTabWidget)
    w.resize(1500, 1250)
    for i in range(tabs.count()):
        tabs.setCurrentIndex(i)
        app.processEvents()
        w.grab().save(os.path.join(sys.argv[1], f'car_console_tab{i + 1}.png'))
    lt.grab().save(os.path.join(sys.argv[1], 'car_console_tab3_full.png'))
    print('已存圖到', sys.argv[1])
# 自走程式沒在跑時按「啟用」：應該跳出提示並維持停用。對話框用計時器關掉
QTimer.singleShot(800, lambda: [x.close() for x in app.topLevelWidgets() if isinstance(x, m.QMessageBox)])
lt.btn.setChecked(True)
QTimer.singleShot(3000, app.quit)
app.exec_()
print('啟用狀態（應該是 False）：', lt.on)
w.lead_tab.force_off()
print('GUI_SMOKE_OK')
os._exit(0)
