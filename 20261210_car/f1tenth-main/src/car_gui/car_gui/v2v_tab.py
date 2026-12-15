"""「⑧ 雙車」分頁：ESP32-C3 雙車通訊（car_v2v 套件）的啟動、連線狀態、對方資料、文字訊息。

- 啟動 / 停止 v2v_bridge（中心線用「⑤ 自走」選的路徑 CSV，兩台車要用同一份）
- 連線狀態：對方在不在線、RSSI、收包率、掉包率、延遲、ESP32 送出成功 / 失敗
- 對方資料：位置、速度、賽道進度 s、橫向偏移 d、前後距離
- 右邊地圖用青色畫出對方的車
- 文字訊息：送一段文字給對方，對方收到會回條（✓ 已收到）
- 地圖：比對兩台載入的是不是同一份地圖；把「⑤ 自走」選的地圖包傳給對方（.pbstream / .pgm / .yaml / 中心線）

ROS 訊息在 ROS 執行緒進來，只寫進有 lock 的暫存；畫面由 QTimer 在 Qt 執行緒更新。
"""
import collections
import datetime
import json
import math
import os
import threading
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMessageBox, QPlainTextEdit, QProgressBar,
    QPushButton, QVBoxLayout, QWidget,
)
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String

OK, WARN, BAD, GRAY = '#1e8449', '#b9770e', '#c0392b', '#888'
STALE_S = 0.5          # 對方資料超過這個時間沒更新就當作過期
LINK_STALE_S = 2.5     # /v2v/link 每秒一次，超過這個時間沒收到 = 節點沒在跑
SMOOTH_MS = 40         # 地圖上對方車子的更新週期（25 Hz）
SMOOTH_MAX_S = 0.3     # 兩包之間最多用車速往前推這麼久


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def colored(text, color, bold=False):
    w = 'font-weight:bold;' if bold else ''
    return f'<span style="color:{color};{w}">{text}</span>'


def car_v2v_installed(ws):
    return os.path.isfile(os.path.join(ws, 'install', 'car_v2v', 'share', 'car_v2v', 'package.xml'))


class V2VTab(QWidget):
    def __init__(self, win, ws):
        super().__init__()
        self.win, self.ros, self.ws = win, win.ros, ws
        self.lock = threading.Lock()
        self.link = None            # (dict, t)
        self.opp = None             # (dict, t)
        self.opp_pose = None        # ((x, y, yaw), t)
        self.alive = None           # (bool, t)
        self.events = collections.deque()   # 文字訊息事件，交給 Qt 執行緒顯示
        self.xfer = {}              # 'tx' / 'rx' -> (dict, t)：地圖包傳輸進度
        self.peer_id = None

        node = self.ros.node
        node.create_subscription(String, '/v2v/link', self._on_link, 10)
        node.create_subscription(String, '/v2v/opponent', self._on_opp, 10)
        node.create_subscription(PoseStamped, '/v2v/opponent_pose', self._on_pose, 10)
        node.create_subscription(Bool, '/v2v/peer_alive', self._on_alive, 10)
        node.create_subscription(String, '/v2v/text_recv', lambda m: self._on_event('recv', m), 10)
        node.create_subscription(String, '/v2v/text_status', lambda m: self._on_event('status', m), 10)
        node.create_subscription(String, '/v2v/map_xfer', self._on_xfer, 10)
        self.pub_text = node.create_publisher(String, '/v2v/send_text', 10)
        self.pub_map = node.create_publisher(String, '/v2v/send_map', 10)

        self._build()
        self.timer = QTimer(self, timeout=self._tick, interval=200)
        self.timer.start()
        # 地圖上的對方車子另外用比較快的計時器畫，兩包之間用車速往前推，才不會一跳一跳
        self.smooth_timer = QTimer(self, timeout=self._smooth_tick, interval=SMOOTH_MS)
        self.smooth_timer.start()

    # ------------------------------------------------------------------ ROS callbacks（ROS 執行緒）
    def _on_xfer(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.xfer[d.get('role')] = (d, time.monotonic())

    def _on_link(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.link = (d, time.monotonic())

    def _on_opp(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.opp = (d, time.monotonic())

    def _on_pose(self, m):
        p = m.pose
        with self.lock:
            self.opp_pose = ((p.position.x, p.position.y, _yaw(p.orientation)), time.monotonic())

    def _on_alive(self, m):
        with self.lock:
            self.alive = (m.data, time.monotonic())

    def _on_event(self, kind, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.events.append((kind, d, datetime.datetime.now()))

    # ------------------------------------------------------------------ UI
    def _label(self):
        lb = QLabel('—')
        lb.setTextFormat(Qt.RichText)
        lb.setTextInteractionFlags(Qt.TextSelectableByMouse)
        return lb

    def _grid(self, layout, rows):
        """每列一個欄位（左欄很窄，兩欄並排會被切掉）。"""
        g = QGridLayout()
        g.setHorizontalSpacing(12)
        g.setVerticalSpacing(3)
        for i, (title, attr) in enumerate(rows):
            lb = self._label()
            lb.setWordWrap(True)
            setattr(self, attr, lb)
            g.addWidget(QLabel(title), i, 0)
            g.addWidget(lb, i, 1)
        g.setColumnStretch(1, 1)
        layout.addLayout(g)

    def _build(self):
        v = QVBoxLayout(self)

        # ---- 節點 ----
        g = QGroupBox('1. 通訊節點')
        gl = QVBoxLayout(g)
        gl.addWidget(self.win._row('v2v', self.start_bridge,
                                   'ros2 launch car_v2v v2v.launch.py centerline_csv:=<⑤ 自走的路徑 CSV>'))
        if not car_v2v_installed(self.ws):
            gl.addWidget(self.win._note(
                '⚠ 這個工作區還沒有 car_v2v 套件。請先：\n'
                'cd src && git clone https://github.com/satellist/f1_communication.git car_v2v\n'
                'cd car_v2v && ./setup_car.sh'))
        gl.addWidget(self.win._note(
            '兩台車都要啟動這個節點。中心線用「⑤ 自走」選的路徑 CSV（兩台車要用同一份，前後距離才對得起來）。'
            '位置要先開「定位」，速度要先開「底盤 VESC」；沒開也能通訊，只是那些欄位會顯示無效。'))
        v.addWidget(g)

        # ---- 連線 ----
        g = QGroupBox('2. 連線狀態')
        gl = QVBoxLayout(g)
        self.lbl_alive = QLabel('—')
        self.lbl_alive.setAlignment(Qt.AlignCenter)
        self.lbl_alive.setMinimumHeight(40)
        gl.addWidget(self.lbl_alive)
        self.lbl_hint = QLabel('')
        self.lbl_hint.setWordWrap(True)
        self.lbl_hint.setStyleSheet('color:#888;')
        gl.addWidget(self.lbl_hint)
        self._grid(gl, [
            ('本車', 'l_me'), ('對方', 'l_peer'),
            ('訊號 RSSI', 'l_rssi'), ('收包率', 'l_rx'),
            ('掉包率', 'l_loss'), ('來回延遲', 'l_rtt'),
            ('最久間隔', 'l_gapmax'), ('本車車速來源', 'l_vsrc'),
            ('ESP32 送出', 'l_tx'), ('USB', 'l_usb'),
        ])
        v.addWidget(g)

        # ---- 對方資料 ----
        g = QGroupBox('3. 對方資料（右邊地圖上的青色車子）')
        gl = QVBoxLayout(g)
        self.lbl_gap = QLabel('—')
        self.lbl_gap.setTextFormat(Qt.RichText)
        self.lbl_gap.setAlignment(Qt.AlignCenter)
        self.lbl_gap.setStyleSheet('font-size:18px;')
        gl.addWidget(self.lbl_gap)
        self._grid(gl, [
            ('位置 x, y', 'l_xy'), ('車頭方向', 'l_yaw'),
            ('速度', 'l_v'), ('圈數', 'l_lap'),
            ('賽道進度 s', 'l_s'), ('橫向偏移 d', 'l_d'),
            ('資料年齡', 'l_age'), ('有效欄位', 'l_valid'),
        ])
        v.addWidget(g)

        # ---- 文字訊息 ----
        g = QGroupBox('4. 文字訊息（測試收發用）')
        gl = QVBoxLayout(g)
        hb = QHBoxLayout()
        self.ed_text = QLineEdit()
        self.ed_text.setPlaceholderText('輸入要傳給對方的文字，按 Enter 送出（最多約 78 個中文字）')
        self.ed_text.returnPressed.connect(self.send_text)
        bt = QPushButton('送出')
        bt.clicked.connect(self.send_text)
        bt_test = QPushButton('送測試訊息')
        bt_test.setToolTip('送一則帶時間的測試訊息')
        bt_test.clicked.connect(lambda: self.send_text(
            f'測試 {datetime.datetime.now():%H:%M:%S}'))
        hb.addWidget(self.ed_text, 1)
        hb.addWidget(bt)
        hb.addWidget(bt_test)
        gl.addLayout(hb)
        self.msg_view = QPlainTextEdit()
        self.msg_view.setReadOnly(True)
        self.msg_view.setMaximumBlockCount(500)
        self.msg_view.setFont(QFont('Monospace', 10))
        self.msg_view.setStyleSheet('background:#1e1e1e;color:#ddd;')
        self.msg_view.setMinimumHeight(160)
        gl.addWidget(self.msg_view)
        gl.addWidget(self.win._note('→ 自己送出的；← 對方送來的。✓ = 對方回條確認收到；✗ = 重送 3 次都沒有回應。'))
        v.addWidget(g)

        # ---- 地圖 ----
        g = QGroupBox('5. 地圖（兩台必須是同一份）')
        gl = QVBoxLayout(g)
        self.lbl_map = QLabel('—')
        self.lbl_map.setTextFormat(Qt.RichText)
        self.lbl_map.setAlignment(Qt.AlignCenter)
        self.lbl_map.setWordWrap(True)
        self.lbl_map.setMinimumHeight(34)
        gl.addWidget(self.lbl_map)
        self._grid(gl, [('本車地圖', 'l_map_me'), ('對方地圖', 'l_map_peer'), ('中心線', 'l_cl')])
        hb = QHBoxLayout()
        self.btn_send_map = QPushButton('📤 把本車的地圖包傳給對方')
        self.btn_send_map.setMinimumHeight(36)
        self.btn_send_map.clicked.connect(self.send_map)
        self.btn_cancel_map = QPushButton('取消')
        self.btn_cancel_map.clicked.connect(lambda: self.pub_map.publish(String(data='cancel')))
        hb.addWidget(self.btn_send_map, 1)
        hb.addWidget(self.btn_cancel_map)
        gl.addLayout(hb)
        self.bar_map = QProgressBar()
        self.bar_map.setRange(0, 1000)
        gl.addWidget(self.bar_map)
        self.lbl_xfer = QLabel('')
        self.lbl_xfer.setTextFormat(Qt.RichText)
        self.lbl_xfer.setWordWrap(True)
        self.lbl_xfer.setTextInteractionFlags(Qt.TextSelectableByMouse)
        gl.addWidget(self.lbl_xfer)
        gl.addWidget(self.win._note(
            '傳的是「⑤ 自走」選的 .pbstream，加上同名的 .pgm / .yaml 和 *_centerline*.csv。'
            '1 MB 的地圖大約 1.5 分鐘，兩台都要停著。對方收到後存成新資料夾（不會蓋掉舊檔），'
            '要自己載入那份地圖並重新啟動通訊節點，上面才會顯示「一致」。超車資產不會傳，要在對方車上自己建。'))
        v.addWidget(g)
        v.addStretch(1)

    # ------------------------------------------------------------------ 動作
    def start_bridge(self):
        cmd = ['ros2', 'launch', 'car_v2v', 'v2v.launch.py',
               f'map_rx_dir:={os.path.join(os.path.dirname(self.ws), "map", "received")}']
        pb = self.win.loc_map.text()
        if pb and os.path.isfile(pb):
            cmd.append(f'map_file:={pb}')     # 地圖指紋：兩台不同會警告
        else:
            self.win.log('v2v', f'⚠ 「⑤ 自走」的 .pbstream 不存在（{pb}），不會比對地圖')
        csv = self.win.auto_csv.text()
        if csv and os.path.isfile(csv):
            cmd.append(f'centerline_csv:={csv}')
        else:
            self.win.log('v2v', f'⚠ 「⑤ 自走」的路徑 CSV 不存在（{csv}），改用 launch 預設的中心線')
        self.win.start_ros('v2v', cmd)

    def send_text(self, text=None):
        if not isinstance(text, str):
            text = self.ed_text.text()
        text = text.strip()
        if not text:
            return
        if not self.win.pm.is_running('v2v') and not self._link_fresh():
            self.msg_view.appendPlainText('⚠ 通訊節點沒有在執行，先按上面的「啟動」')
            return
        self.pub_text.publish(String(data=text))
        self.ed_text.clear()

    def send_map(self):
        pb = self.win.loc_map.text()
        if not (pb and os.path.isfile(pb)):
            QMessageBox.warning(self, '傳送地圖', f'「⑤ 自走」選的 .pbstream 不存在：\n{pb}')
            return
        if not self._link_fresh():
            QMessageBox.warning(self, '傳送地圖', '通訊節點沒有在執行，先按上面的「啟動」。')
            return
        busy = [k for k in ('pursuit', 'overtake') if self.win.pm.is_running(k)]
        if busy:
            QMessageBox.warning(self, '傳送地圖', '自走 / 超車正在執行，請先停止再傳地圖。')
            return
        try:
            from car_v2v.map_xfer import collect_map_files
            files = collect_map_files(pb)
        except Exception as e:
            QMessageBox.warning(self, '傳送地圖', str(e))
            return
        size = sum(os.path.getsize(f) for f in files)
        txt = '\n'.join(f'  {os.path.basename(f)}' for f in files)
        if QMessageBox.question(
                self, '傳送地圖',
                f'要把這 {len(files)} 個檔（共 {size / 1e6:.2f} MB）傳給對方嗎？\n{txt}\n\n'
                '兩台車都要停著，大約 1～2 分鐘。') != QMessageBox.Yes:
            return
        self.pub_map.publish(String(data=pb))
        self.win.log('v2v', f'開始傳地圖包：{os.path.basename(pb)}')

    def _smooth_tick(self):
        """25 Hz：把對方畫在地圖上。兩包之間（約 33 ms，掉包時更久）用對方的車速往前推。"""
        now = time.monotonic()
        with self.lock:
            link, opp, pose, alive = self.link, self.opp, self.opp_pose, self.alive
        ok = (link is not None and now - link[1] < LINK_STALE_S and alive is not None
              and now - alive[1] < 1.0 and alive[0] and pose is not None and now - pose[1] < STALE_S)
        if not ok:
            self.win.map_view.set_opponent(None)
            return
        (x, y, yaw), t = pose
        if opp is not None and opp[0].get('speed_valid'):
            dt = min(now - t, SMOOTH_MAX_S)
            v = opp[0].get('v', 0.0)
            x, y = x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw)
        pid = link[0].get('peer_id')
        self.win.map_view.set_opponent((x, y, yaw), f'對方 #{pid}' if pid is not None else '對方')

    def _link_fresh(self):
        with self.lock:
            return self.link is not None and time.monotonic() - self.link[1] < LINK_STALE_S

    # ------------------------------------------------------------------ 畫面更新（Qt 執行緒）
    def _tick(self):
        now = time.monotonic()
        with self.lock:
            link, opp, pose, alive = self.link, self.opp, self.opp_pose, self.alive
            events = list(self.events)
            self.events.clear()

        for kind, d, ts in events:
            self._show_event(kind, d, ts)

        link_ok = link is not None and now - link[1] < LINK_STALE_S
        peer_alive = link_ok and alive is not None and now - alive[1] < 1.0 and alive[0]

        # 上方狀態列
        if not link_ok:
            self.win._badge(self.win.lbl_v2v, '雙車 未啟動', None if not self.win.pm.is_running('v2v') else False)
        elif peer_alive:
            self.win._badge(self.win.lbl_v2v, f'雙車 連線 {link[0].get("rssi")} dBm', True)
        else:
            self.win._badge(self.win.lbl_v2v, '雙車 對方離線', False)

        # 地圖上的對方由 _smooth_tick 畫
        if not self.isVisible():
            return
        with self.lock:
            xfer = dict(self.xfer)
        self._update_map(link[0] if link_ok else None,
                         opp[0] if (opp and peer_alive and now - opp[1] < STALE_S) else None, xfer, now)
        self._update_link(link[0] if link_ok else None, peer_alive)
        self._update_opp(opp[0] if (opp and peer_alive and now - opp[1] < STALE_S) else None,
                         None if opp is None else now - opp[1])

    def _update_map(self, link, o, xfer, now):
        me = link.get('map_id') if link else None
        peer = o.get('map_id') if o else None
        self.l_map_me.setText('—' if link is None else (
            f'{os.path.basename(link.get("map_file") or "")}　指紋 {me}' if me
            else colored('沒有設定（先在「⑤ 自走」選 .pbstream，再重新啟動通訊節點）', WARN)))
        if o is None:
            self.l_map_peer.setText('—')
            self.l_cl.setText('—')
            self.lbl_map.setText(colored('沒有對方的資料', GRAY))
        else:
            self.l_map_peer.setText(f'指紋 {peer}' if peer else colored(
                '對方沒有送地圖資訊' + ('' if o.get('new_proto') else '（對方是舊版程式）'), WARN))
            cm = o.get('cl_match')
            self.l_cl.setText(colored('一致', OK) if cm else (
                colored('不一致：前後距離不能用', BAD, True) if cm is False else colored('無法比對', GRAY)))
            mm = o.get('map_match')
            if mm:
                self.lbl_map.setText(colored('✔ 兩台是同一份地圖', OK, True))
            elif mm is False:
                self.lbl_map.setText(colored('✘ 兩台的地圖不一樣！對方的位置不能用，超車會停止', BAD, True))
            else:
                self.lbl_map.setText(colored('無法比對地圖（有一台沒有地圖資訊）', WARN, True))
        # 傳輸進度：顯示最近有更新的那一筆
        cur = max(xfer.values(), key=lambda e: e[1]) if xfer else None
        active = cur is not None and cur[0].get('state') in ('packing', 'offering', 'sending', 'verifying',
                                                             'receiving') and now - cur[1] < 12.0
        self.btn_send_map.setEnabled(link is not None and not active)
        self.btn_cancel_map.setEnabled(bool(active and cur[0].get('role') == 'tx'))
        if cur is None:
            self.bar_map.setValue(0)
            self.lbl_xfer.setText('')
            return
        d = cur[0]
        role = '傳送' if d.get('role') == 'tx' else '接收'
        st = d.get('state')
        self.bar_map.setValue(int(10 * d.get('pct', 0)))
        name = d.get('name', '')
        zh = {'packing': '打包中…', 'offering': '等待對方回應…', 'sending': '傳送中', 'verifying': '核對中…',
              'receiving': '接收中'}
        if st == 'done':
            where = f'　已存到 {d.get("dest")}' if d.get('dest') else ''
            self.lbl_xfer.setText(colored(f'✔ {role}完成：{name}{where}', OK, True))
        elif st == 'failed':
            self.lbl_xfer.setText(colored(f'✘ {role}失敗：{d.get("error")}', BAD, True))
        elif not active:
            self.lbl_xfer.setText(colored(f'{role}中斷：沒有進度（通訊節點還在跑嗎？）', WARN))
        else:
            self.lbl_xfer.setText(f'{role} {name}：{zh.get(st, st)} {d.get("pct", 0):.0f}%')

    def _update_link(self, d, peer_alive):
        if d is None:
            running = self.win.pm.is_running('v2v')
            self.lbl_alive.setText('節點啟動中…' if running else '通訊節點沒有執行')
            self.lbl_hint.setText('' if running else '按上面的「啟動」。')
            self.lbl_alive.setStyleSheet(f'font-size:18px;font-weight:bold;color:white;'
                                         f'background:{WARN if running else GRAY};border-radius:6px;')
            for a in ('l_me', 'l_peer', 'l_rssi', 'l_rx', 'l_loss', 'l_rtt', 'l_gapmax', 'l_vsrc', 'l_tx', 'l_usb'):
                getattr(self, a).setText('—')
            return
        if peer_alive:
            self.lbl_alive.setText('● 對方在線')
            self.lbl_hint.setText('')
            bg = OK
        elif not d.get('usb_connected'):
            self.lbl_alive.setText('✘ 本車 ESP32 沒連上')
            self.lbl_hint.setText('檢查 ESP32 的 USB 線；ls /dev/serial/by-id/ 應該看得到 Espressif。')
            bg = BAD
        else:
            self.lbl_alive.setText('○ 收不到對方')
            self.lbl_hint.setText('對方的通訊節點有開嗎？兩台的頻道 / group 要一樣；距離太遠或遮蔽也會收不到。')
            bg = BAD
        self.lbl_alive.setStyleSheet(f'font-size:18px;font-weight:bold;color:white;background:{bg};border-radius:6px;')

        self.l_me.setText(f'#{d.get("my_id")}　{d.get("my_mac") or "—"}')
        self.l_peer.setText(f'#{d.get("peer_id")}　{d.get("peer_mac")}' if d.get('peer_mac') else '—')
        rssi = d.get('rssi')
        if rssi is None or not peer_alive:
            self.l_rssi.setText('—')
        else:
            c = OK if rssi > -70 else (WARN if rssi > -85 else BAD)
            self.l_rssi.setText(colored(f'{rssi} dBm', c, True))
        rx = d.get('rx_hz') or 0.0
        self.l_rx.setText(colored(f'{rx:.0f} 包/秒', OK if rx >= 25 else (WARN if rx >= 10 else BAD)))
        loss = d.get('loss_pct') or 0.0
        self.l_loss.setText(colored(f'{loss:.1f} %', OK if loss < 5 else (WARN if loss < 20 else BAD)))
        rtt = d.get('rtt_ms')
        self.l_rtt.setText('—' if rtt is None else colored(f'{rtt:.0f} ms', OK if rtt < 50 else WARN))
        g = d.get('rx_gap_max_ms')      # 正常約 33 ms；常超過 100 ms 就是無線或對方那邊在卡
        self.l_gapmax.setText('—' if g is None else colored(
            f'{g:.0f} ms', OK if g < 80 else (WARN if g < 150 else BAD)))
        self.l_vsrc.setText(d.get('speed_src') or colored('沒有（送出的車速無效；要開底盤 VESC）', WARN))
        ok_, fail = d.get('esp_tx_ok'), d.get('esp_tx_fail')
        self.l_tx.setText('—' if ok_ is None else
                          f'成功 {ok_}　' + colored(f'失敗 {fail}', BAD if fail else GRAY))
        port = (d.get('port') or '').split('unit_')[-1]
        self.l_usb.setText(colored('已連上 ', OK) + port if d.get('usb_connected') else colored('未連上', BAD))

    def _update_opp(self, o, age):
        if o is None:
            self.lbl_gap.setText(colored('沒有對方的資料' if age is None else f'對方資料已過期（{age:.1f} 秒前）', GRAY))
            for a in ('l_xy', 'l_yaw', 'l_v', 'l_lap', 'l_s', 'l_d', 'l_age', 'l_valid'):
                getattr(self, a).setText('—')
            return
        gap = o.get('gap')
        if gap is None:
            self.lbl_gap.setText(colored('前後距離：需要兩台都有定位 + 同一條中心線', GRAY))
        elif gap >= 0:
            self.lbl_gap.setText(colored(f'對方在前面 {gap:.2f} m', '#3498db', True))
        else:
            self.lbl_gap.setText(colored(f'對方在後面 {-gap:.2f} m', '#e67e22', True))
        pv, tv, sv = o.get('pose_valid'), o.get('track_valid'), o.get('speed_valid')
        na = colored('無效', GRAY)
        self.l_xy.setText(f'{o["x"]:.2f}, {o["y"]:.2f} m' if pv else na)
        self.l_yaw.setText(f'{math.degrees(o["yaw"]):.0f}°' if pv else na)
        self.l_v.setText(f'{o["v"]:.2f} m/s' if sv else na)
        self.l_lap.setText(str(o['lap']) if tv else na)
        self.l_s.setText(f'{o["s"]:.2f} m' if tv else na)
        self.l_d.setText((f'{o["d"]:+.2f} m（' + ('左' if o['d'] >= 0 else '右') + '）') if tv else na)
        self.l_age.setText(f'{o.get("age_ms", 0):.0f} ms')
        flags = [('位置', pv), ('速度', sv), ('賽道', tv)]
        self.l_valid.setText('　'.join(colored(n, OK if f else BAD) for n, f in flags))

    def _show_event(self, kind, d, ts):
        t = f'{ts:%H:%M:%S}'
        if kind == 'recv':
            self.msg_view.appendPlainText(f'← {t}  #{d.get("from_id")} 說：{d.get("text")}')
            return
        mid, text, st = d.get('msg_id'), d.get('text'), d.get('status')
        if st == 'sent':
            self.msg_view.appendPlainText(f'→ {t}  [{mid}] {text}　…傳送中')
        elif st == 'acked':
            self.msg_view.appendPlainText(f'   ✓ [{mid}] 對方已收到（{d.get("rtt_ms")} ms）')
        elif st == 'failed':
            self.msg_view.appendPlainText(f'   ✗ [{mid}] 對方沒有回應')
