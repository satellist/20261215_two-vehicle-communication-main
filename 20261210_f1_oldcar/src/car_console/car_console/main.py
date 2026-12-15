"""車輛控制台：啟動感測器 → 用共用地圖定位（車子放哪裡都可以）→ 雙車通訊 → 當前車自走。

    ros2 run car_console car_console        （或工作區根目錄的 ./start_console.sh）

這個 GUI 只「啟動 / 停止」程式、顯示狀態、送設定，本身不含控制邏輯：
    感測器    ros2 launch my_robot_bringup robot.launch.py
    定位      ros2 launch my_cartographer_config frozen_map.launch.py pbstream:=…
    找位置    ros2 run car_relocalize relocalize --map …
    車速估計  ros2 launch vehicle_state_estimator cartographer_velocity.launch.py
    通訊      ros2 run car_v2v v2v_bridge --ros-args --params-file …/v2v.yaml -p …
    自走      ros2 launch car_lead lead.launch.py …（分頁 ③，見 lead_tab.py）
GUI 自己會發布的只有：
    緊急停止  /commands/motor/speed = 0
    啟用自走  /lead/enable（持續訊號；GUI 關掉或當掉車子就停）和 /lead/config（速度 / 讓路設定）
"""
import collections
import datetime
import glob
import math
import os
import re
import sys
import time

import numpy as np
from PyQt5.QtCore import QSettings, Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QGridLayout, QGroupBox, QHBoxLayout,
    QLabel, QLineEdit, QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar, QPushButton, QScrollArea,
    QSpinBox, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

from car_console.lead_tab import LeadTab
from car_console.map_view import MapView
from car_console.process_manager import ProcessManager
from car_console.ros_side import RosSide
from car_relocalize import poses
from car_relocalize.core import GridMap

TITLES = {'robot': '感測器', 'loc': '定位', 'reloc': '找位置', 'vel': '車速估計', 'v2v': '通訊',
          'lead': '自走', 'gui': 'GUI'}
OK, WARN, BAD, GRAY = '#2ecc71', '#f39c12', '#e74c3c', '#888'
# 雙車通訊的狀態碼（car_v2v/protocol.py）。本車 = 前車（car_lead 送出）；對方 = 後車（car_overtake 送出）
EGO_STATE_ZH = {'NORMAL': '正常', 'YIELDING': '讓路中（降速）', 'STOP': '停止'}
PEER_STATE_ZH = {0: '巡航', 1: '跟車 / 準備超車', 2: '讓路', 3: '超車中', 4: '超車完成，回正', 255: '停止'}
# (參數, 標籤, 預設, 最小, 最大, 說明)：通訊節點的進階參數，預設值會從 config/v2v.yaml 讀
V2V_ADV = [
    ('channel', 'ESP-NOW 頻道', 1, 1, 13, '兩台必須相同。避開現場 2.4 GHz WiFi 用的頻道（1 / 6 / 11 擇一）。'),
    ('group_id', '隊伍代號', 7, 0, 255, '兩台必須相同；別隊用不同值就收不到彼此。'),
    ('tx_power_qdbm', '發射功率 (0.25 dBm)', 60, 8, 78, '60 = 15 dBm。小板子收包不穩時降到 34。'),
    ('car_id', '車號', 0, 0, 255, '0 = 依 ESP32 MAC 自動。兩台撞號（記錄會報錯）時其中一台改掉。'),
    ('send_rate', '發送頻率 (Hz)', 30.0, 5.0, 50.0, '後車需要 30 Hz 不間斷的資料，不要調低。'),
    ('peer_timeout', '離線判定 (秒)', 0.3, 0.1, 2.0, '超過這麼久沒收到對方就算離線。'),
    ('pose_jump_dist', '定位跳動門檻 (m)', 0.5, 0.0, 5.0,
     '位置一次跳超過這麼多（重定位的瞬間）就暫停送位置 1 秒，對方會當成沒有對手而停車。0 = 不檢查。'),
]
RX_DIR = os.environ.get('V2V_RX_DIR', '~/maps/v2v_received')
CAND_RE = re.compile(r'候選 (\d+): \((-?[\d.]+), (-?[\d.]+)\) (-?\d+)°\s+分數 ([\d.]+)')


def workspace():
    ws = os.environ.get('CAR_WS')
    if ws:
        return ws
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.abspath(os.path.join(get_package_share_directory('car_console'), '..', '..', '..', '..'))
    except Exception:  # noqa: BLE001
        return os.getcwd()


def colored(text, color, bold=False):
    return f'<span style="color:{color};{"font-weight:bold;" if bold else ""}">{text}</span>'


def v2v_yaml():
    """(config/v2v.yaml 的路徑, 裡面的參數 dict)。找不到套件時回傳 (None, {})。"""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('car_v2v'), 'config', 'v2v.yaml')
        with open(path, encoding='utf-8') as f:
            return path, (yaml.safe_load(f) or {}).get('v2v_bridge', {}).get('ros__parameters', {})
    except Exception:  # noqa: BLE001
        return None, {}


def esp32_ports():
    """ESP32 通訊模組（Espressif USB）實際的 /dev/ttyACM*。"""
    return {os.path.realpath(p) for p in glob.glob('/dev/serial/by-id/*Espressif*')}


def auto_vesc_port():
    """找 VESC 的 USB 序列埠，不依賴 ttyACM 編號；找不到回傳空字串。"""
    esp = esp32_ports()
    if os.path.exists('/dev/sensors/vesc') and os.path.realpath('/dev/sensors/vesc') not in esp:
        return '/dev/sensors/vesc'
    for p in sorted(glob.glob('/dev/serial/by-id/*')):
        if os.path.realpath(p) not in esp and re.search(r'STMicro|VESC|ChibiOS', p, re.I):
            return p
    return ''


def ros_str(value):
    """字串參數寫成 YAML 單引號字串，路徑裡有空白或特殊字元也不會被解析錯。"""
    return "'" + str(value).replace("'", "''") + "'"


def find_maps():
    """[(顯示名稱, .pbstream 路徑)]：收到的地圖包在前（新的在上），再來是 ~/maps 底下其他的。"""
    out, seen = [], set()
    rx = os.path.expanduser(RX_DIR)
    for tag, pattern in (('收到', os.path.join(glob.escape(rx), '*', '*.pbstream')),
                         ('本機', os.path.join(glob.escape(os.path.expanduser('~/maps')), '**', '*.pbstream'))):
        for p in sorted(glob.glob(pattern, recursive=True), key=os.path.getmtime, reverse=True):
            if p in seen:
                continue
            seen.add(p)
            t = datetime.datetime.fromtimestamp(os.path.getmtime(p)).strftime('%m-%d %H:%M')
            out.append((f'[{tag}] {os.path.basename(p)}　{t}', p))
    return out


def load_csv_xy(path):
    pts = []
    with open(path) as f:
        for line in f:
            c = line.strip().split(',')
            try:
                pts.append((float(c[0]), float(c[1])))
            except (ValueError, IndexError):
                continue
    return pts


class ProcRow(QWidget):
    def __init__(self, title, on_start, on_stop, hint=''):
        super().__init__()
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 2, 0, 2)
        self.dot = QLabel('●')
        self.dot.setFixedWidth(18)
        lab = QLabel(title)
        lab.setToolTip(hint)
        self.b1, self.b0 = QPushButton('啟動'), QPushButton('停止')
        self.b1.clicked.connect(on_start)
        self.b0.clicked.connect(on_stop)
        for w, s in ((self.dot, 0), (lab, 1), (self.b1, 0), (self.b0, 0)):
            lay.addWidget(w, s)
        self.set_running(False)

    def set_running(self, on):
        self.dot.setStyleSheet(f'color: {OK if on else "#777"};')
        self.b1.setEnabled(not on)
        self.b0.setEnabled(on)


class Console(QMainWindow):
    def __init__(self):
        super().__init__()
        self.ws = workspace()
        self.setWindowTitle(f'車輛控制台　{self.ws}　ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}')
        self.resize(1280, 800)
        self.cfg = QSettings('f1tenth', 'car_console')
        self.ros = RosSide()
        self.pm = ProcessManager(self)
        self.pm.output.connect(self._on_output)
        self.pm.state_changed.connect(self._on_state)
        self.pm.finished.connect(self._on_finished)
        self.rows = {}
        self.map_info = None          # poses.find_map 的結果
        self.cands = []               # 找位置的候選 [(x, y, yaw, score)]
        self.pending = []             # [(條件 fn, 動作 fn, 逾時時間)]
        self.estop_until = 0.0
        self.xfer_seen = None
        self.used_map = {}            # 'loc' / 'v2v' -> 啟動時用的 .pbstream
        self.mapinfo_txt = ''
        self.texts = collections.deque(maxlen=200)
        self._build()
        self.refresh_maps(self.cfg.value('map', ''))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(100)
        self.n = 0

    # ================================================================ 畫面
    def _build(self):
        top = QHBoxLayout()
        self.badges = {}
        for k in ('vesc', 'scan', 'imu', 'loc', 'v2v', 'map'):
            b = QLabel('…')
            self.badges[k] = b
            top.addWidget(b)
        top.addStretch(1)
        stop = QPushButton('緊急停止（馬達歸零）')
        stop.setStyleSheet('font-size: 16px; font-weight: bold; padding: 6px 18px; background: #c0392b; color: white;')
        stop.clicked.connect(self.estop)
        top.addWidget(stop)

        self.map_view = MapView()
        tabs = QTabWidget()
        page_start, page_v2v = self._tab_start(), self._tab_v2v()
        self.lead_tab = LeadTab(self)
        for page, name in ((page_start, '① 啟動與定位'), (page_v2v, '② 雙車通訊'),
                           (self.lead_tab, '③ 自走（前車）')):
            sa = QScrollArea()          # 小螢幕時可以捲動，不會把字擠在一起
            sa.setWidgetResizable(True)
            sa.setFrameShape(QScrollArea.NoFrame)
            sa.setWidget(page)
            tabs.addTab(sa, name)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(4000)
        self.log_view.setFont(QFont('monospace', 9))

        right = QSplitter(Qt.Vertical)
        right.addWidget(tabs)
        right.addWidget(self.log_view)
        right.setSizes([520, 220])
        sp = QSplitter(Qt.Horizontal)
        sp.addWidget(self.map_view)
        sp.addWidget(right)
        sp.setSizes([640, 640])
        c = QWidget()
        v = QVBoxLayout(c)
        v.addLayout(top)
        v.addWidget(sp, 1)
        self.setCentralWidget(c)

    def _row(self, key, on_start, hint=''):
        r = ProcRow(TITLES[key], on_start, lambda: self.pm.stop(key), hint)
        self.rows[key] = r
        return r

    @staticmethod
    def _note(text):
        lab = QLabel(text)
        lab.setWordWrap(True)
        lab.setStyleSheet(f'color: {GRAY};')
        return lab

    def _tab_start(self):
        w = QWidget()
        v = QVBoxLayout(w)

        g = QGroupBox('1. 感測器（VESC + 雷達 + 固定 TF）')
        gl = QVBoxLayout(g)
        h = QHBoxLayout()
        h.addWidget(QLabel('VESC 埠'))
        self.vesc_port = QComboBox()
        self.vesc_port.setEditable(True)
        self.vesc_port.addItem('')
        self.vesc_port.addItems(sorted(p for p in glob.glob('/dev/serial/by-id/*') if 'Espressif' not in p))
        self.vesc_port.setCurrentText(self.cfg.value('vesc_port', ''))
        self.vesc_port.setToolTip('空白 = 自動找 VESC（/dev/sensors/vesc 或 STM 的 USB 序列埠）；\n'
                                  '不要用 /dev/ttyACM 編號：重開機後編號會換，可能變成 ESP32 或雷達')
        h.addWidget(self.vesc_port, 1)
        gl.addLayout(h)
        gl.addWidget(self._row('robot', self.start_robot, 'ros2 launch my_robot_bringup robot.launch.py'))
        v.addWidget(g)

        g = QGroupBox('2. 地圖')
        gl = QVBoxLayout(g)
        h = QHBoxLayout()
        self.map_combo = QComboBox()
        self.map_combo.currentIndexChanged.connect(self._on_map_selected)
        b1, b2 = QPushButton('重新整理'), QPushButton('瀏覽')
        b1.clicked.connect(lambda: self.refresh_maps(self.map_path()))
        b2.clicked.connect(self.browse_map)
        h.addWidget(self.map_combo, 1)
        h.addWidget(b1)
        h.addWidget(b2)
        gl.addLayout(h)
        self.lbl_mapinfo = QLabel('')
        self.lbl_mapinfo.setWordWrap(True)
        gl.addWidget(self.lbl_mapinfo)
        gl.addWidget(self._note(f'對方用 ESP32 傳來的地圖包會出現在最上面（{RX_DIR}）。'
                                '兩台車要用同一份 .pbstream，座標才對得起來。'))
        v.addWidget(g)

        g = QGroupBox('3. 定位（車子放在賽道任何位置都可以）')
        gl = QVBoxLayout(g)
        one = QPushButton('一鍵：定位 + 自動找位置 + 通訊')
        one.setStyleSheet('font-size: 15px; font-weight: bold; padding: 8px;')
        one.clicked.connect(self.one_key)
        gl.addWidget(one)
        gl.addWidget(self._row('loc', self.start_loc,
                               'ros2 launch my_cartographer_config frozen_map.launch.py pbstream:=…'))
        h = QHBoxLayout()
        b = QPushButton('自動找位置')
        b.clicked.connect(lambda: self.relocalize())
        self.pick = QSpinBox()
        self.pick.setRange(1, 9)
        bp = QPushButton('改用這個候選')
        bp.clicked.connect(lambda: self.relocalize(pick=self.pick.value()))
        self.chk_force = QCheckBox('不確定也套用')
        h.addWidget(b, 1)
        h.addWidget(self.chk_force)
        h.addWidget(QLabel('候選'))
        h.addWidget(self.pick)
        h.addWidget(bp)
        gl.addLayout(h)
        self.lbl_reloc = QLabel('')
        self.lbl_reloc.setWordWrap(True)
        self.lbl_reloc.setTextFormat(Qt.RichText)
        gl.addWidget(self.lbl_reloc)
        gl.addWidget(self._note('找位置時車子要靜止。套用後地圖上的橘色車子會跳到正確位置，紅色雷達點要貼齊牆壁。'
                                '賽道有長得很像的地方時會回報「不確定」而不套用：換個位置 / 方向再試，或選候選。'))
        gl.addWidget(self._row('vel', lambda: self.start('vel', [
            'ros2', 'launch', 'vehicle_state_estimator', 'cartographer_velocity.launch.py']),
            'ros2 launch vehicle_state_estimator cartographer_velocity.launch.py（選用）'))
        v.addWidget(g)
        v.addStretch(1)
        return w

    def _tab_v2v(self):
        w = QWidget()
        v = QVBoxLayout(w)
        g = QGroupBox('通訊節點（ESP32）')
        gl = QVBoxLayout(g)
        h = QHBoxLayout()
        h.addWidget(QLabel('這台車的 ERPM 換算值'))
        self.gain = QLineEdit(self.cfg.value('gain', '4614.0'))
        self.gain.setFixedWidth(90)
        self.gain.setToolTip('ERPM ÷ 這個值 = 車速 (m/s)。往前開時「本車車速」要是正的；是負的就填負值。')
        self.gain.editingFinished.connect(lambda: self.cfg.setValue('gain', self.gain.text()))
        h.addWidget(self.gain)
        h.addWidget(self._note('通訊送車速、自走送轉速都用這個值'))
        h.addStretch(1)
        gl.addLayout(h)
        gl.addWidget(self._row('v2v', self.start_v2v, 'ros2 run car_v2v v2v_bridge --ros-args …'))
        self.link = self._grid(gl, [('usb', 'ESP32'), ('peer', '對方'), ('quality', '連線品質'),
                                    ('speed', '本車車速'), ('ego', '本車送出的位置'), ('state', '本車狀態')])
        v.addWidget(g)

        self.v2v_yaml, defaults = v2v_yaml()
        g = QGroupBox('進階參數（勾選才會覆蓋 config/v2v.yaml；改了要重新啟動通訊）')
        g.setCheckable(True)
        g.setChecked(str(self.cfg.value('v2v/adv', 'false')).lower() == 'true')
        g.toggled.connect(lambda on: self.cfg.setValue('v2v/adv', 'true' if on else 'false'))
        grid = QGridLayout(g)
        self.v2v_adv_box, self.v2v_adv = g, {}
        for i, (key, label, default, lo, hi, tip) in enumerate(V2V_ADV):
            is_int = isinstance(default, int)
            sp = QSpinBox() if is_int else QDoubleSpinBox()
            sp.setRange(lo, hi)
            if not is_int:
                sp.setDecimals(2)
                sp.setSingleStep(0.1 if hi <= 5 else 1.0)
            try:
                val = (int if is_int else float)(self.cfg.value(f'v2v/{key}', defaults.get(key, default)))
            except (TypeError, ValueError):
                val = default
            sp.setValue(val)
            lab = QLabel(label)
            for x in (lab, sp):
                x.setToolTip(tip)
            grid.addWidget(lab, i // 2, (i % 2) * 2)
            grid.addWidget(sp, i // 2, (i % 2) * 2 + 1)
            self.v2v_adv[key] = sp
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        if self.v2v_yaml is None:
            g.setChecked(False)
            g.setEnabled(False)
            g.setToolTip('找不到 car_v2v 的設定檔（沒有 source install/setup.bash？）')
        v.addWidget(g)

        g = QGroupBox('地圖')
        gl = QVBoxLayout(g)
        self.lbl_match = QLabel('')
        self.lbl_match.setTextFormat(Qt.RichText)
        self.lbl_match.setStyleSheet('font-size: 15px;')
        gl.addWidget(self.lbl_match)
        self.mapg = self._grid(gl, [('me', '本車地圖'), ('peer', '對方地圖'), ('cl', '中心線')])
        self.bar = QProgressBar()
        self.bar.setRange(0, 1000)
        gl.addWidget(self.bar)
        self.lbl_xfer = QLabel('')
        self.lbl_xfer.setWordWrap(True)
        self.lbl_xfer.setTextFormat(Qt.RichText)
        gl.addWidget(self.lbl_xfer)
        h = QHBoxLayout()
        self.btn_use = QPushButton('改用剛收到的地圖（重新定位）')
        self.btn_use.setEnabled(False)
        self.btn_use.clicked.connect(self.use_received)
        bs = QPushButton('把本車地圖傳給對方')
        bs.clicked.connect(self.send_map)
        bc = QPushButton('取消傳送')
        bc.clicked.connect(lambda: self.ros.send_map('cancel'))
        for b in (self.btn_use, bs, bc):
            h.addWidget(b)
        gl.addLayout(h)
        gl.addWidget(self._note('傳地圖時兩台車都要靜止，1 MB 大約 2 分鐘。'))
        v.addWidget(g)

        g = QGroupBox('對方車輛')
        gl = QVBoxLayout(g)
        self.opp = self._grid(gl, [('state', '狀態'), ('pose', '位置'), ('v', '車速'),
                                   ('track', '賽道進度 / 前後距離'), ('age', '資料年齡')])
        v.addWidget(g)

        g = QGroupBox('測試訊息')
        gl = QVBoxLayout(g)
        h = QHBoxLayout()
        self.txt = QLineEdit()
        self.txt.setPlaceholderText('輸入文字，按 Enter 送給對方')
        self.txt.returnPressed.connect(self.send_text)
        b = QPushButton('送出')
        b.clicked.connect(self.send_text)
        h.addWidget(self.txt, 1)
        h.addWidget(b)
        gl.addLayout(h)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumHeight(110)
        gl.addWidget(self.txt_log)
        v.addWidget(g)
        v.addStretch(1)
        return w

    @staticmethod
    def _grid(layout, rows):
        g = QGridLayout()
        out = {}
        for i, (k, name) in enumerate(rows):
            g.addWidget(QLabel(name), i, 0)
            lab = QLabel('—')
            lab.setTextFormat(Qt.RichText)
            lab.setTextInteractionFlags(Qt.TextSelectableByMouse)
            g.addWidget(lab, i, 1)
            out[k] = lab
        g.setColumnStretch(1, 1)
        layout.addLayout(g)
        return out

    # ================================================================ 記錄
    def log(self, key, text):
        self._on_output(key, text)

    def _on_output(self, key, line):
        self.log_view.appendPlainText(f'[{TITLES.get(key, key)}] {line}')
        if key == 'reloc':
            self._on_reloc_line(line)

    def _on_state(self, key, running):
        if key in self.rows:
            self.rows[key].set_running(running)

    def _ask(self, text):
        return QMessageBox.question(self, '確認', text) == QMessageBox.Yes

    # ================================================================ 程序
    def start(self, key, cmd):
        if self.pm.is_running(key):
            return False
        return self.pm.start(key, TITLES[key], cmd, cwd=self.ws)

    def after(self, cond, action, timeout=15.0):
        """等 cond() 成立後執行 action（例如等舊程序停完再啟動新的）。"""
        self.pending.append((cond, action, time.monotonic() + timeout))

    def restart(self, key, starter):
        if self.pm.is_running(key):
            self.pm.stop(key)
            self.after(lambda: not self.pm.is_running(key), starter)
        else:
            starter()

    def start_robot(self):
        if self.ros.hz('scan') > 1.0 and not self._ask(
                '已經有 /scan 在發布（感測器在別的終端啟動了？）。\n同一顆雷達不能開兩個驅動，還是要啟動嗎？'):
            return
        port = self.vesc_port.currentText().strip()
        self.cfg.setValue('vesc_port', port)
        if not port:
            # vesc_driver 設定檔寫死 /dev/ttyACM1，但 ttyACM 編號每次開機可能不同
            # （ESP32 搶到 ACM1 時，VESC 驅動會讀到 ESP32 的資料、一直 Out-of-sync 然後當掉）
            port = auto_vesc_port()
            if port:
                self.log('gui', f'VESC 埠自動選 {port}')
            else:
                self.log('gui', '⚠ 找不到 VESC 的 USB（/dev/sensors/vesc 或 STM 序列埠）：改用 vesc_driver 設定檔裡的埠')
        elif 'Espressif' in port or os.path.realpath(port) in esp32_ports():
            self.log('gui', f'⚠ {port} 是 ESP32 通訊模組，不是 VESC；VESC 埠請留空讓程式自動找')
        cmd = ['ros2', 'launch', 'my_robot_bringup', 'robot.launch.py']
        if port:
            cmd.append(f'vesc_port:={port}')
        self.start('robot', cmd)

    def _external(self, node_name):
        try:
            return node_name in self.ros.node.get_node_names()
        except Exception:  # noqa: BLE001
            return False

    def start_loc(self):
        if self.map_info is None:
            QMessageBox.warning(self, '沒有地圖', '先在「2. 地圖」選一份地圖（或請對方把地圖傳過來）。')
            return False
        if not self.pm.is_running('loc') and self._external('cartographer_node'):
            QMessageBox.warning(self, 'Cartographer 已經在跑',
                                '偵測到別的終端啟動的 cartographer_node。先把它停掉（建圖和定位不能同時開）。')
            return False
        self.lbl_reloc.setText('')
        self.used_map['loc'] = self.map_info['pbstream']
        return self.start('loc', ['ros2', 'launch', 'my_cartographer_config', 'frozen_map.launch.py',
                                  f'pbstream:={self.map_info["pbstream"]}'])

    def relocalize(self, pick=0, wait=10):
        if self.map_info is None:
            QMessageBox.warning(self, '沒有地圖', '先選一份地圖。')
            return
        if self.pm.is_running('reloc'):
            return
        if self.lead_tab.on:
            QMessageBox.warning(self, '自走啟用中', '找位置會讓定位跳動。先取消「③ 自走」的啟用。')
            return
        if not self.pm.is_running('loc') and not self._external('cartographer_node'):
            QMessageBox.warning(self, '定位還沒啟動', '先啟動「定位」（或按「一鍵」）。')
            return
        v = self.ros.vesc()
        if v is not None and abs(v[1]) > 300:
            QMessageBox.warning(self, '車子在動', '找位置時車子要靜止。')
            return
        cmd = ['ros2', 'run', 'car_relocalize', 'relocalize', '--map', self.map_info['yaml'], '--wait', str(wait)]
        if pick:
            cmd += ['--pick', str(pick)]
        elif self.chk_force.isChecked():
            cmd.append('--force')
        self.cands = []
        self.map_view.set_candidate(None)
        self.lbl_reloc.setText('比對中…')
        self.start('reloc', cmd)

    def _on_reloc_line(self, line):
        m = CAND_RE.search(line)
        if m:
            x, y, deg, sc = float(m.group(2)), float(m.group(3)), float(m.group(4)), float(m.group(5))
            self.cands.append((x, y, math.radians(deg), sc))
            if m.group(1) == '1':
                self.map_view.set_candidate((x, y, math.radians(deg)), None, f'候選 1（{sc:.2f}）')
        s = line.strip()
        if s[:1] in ('✔', '⚠', '✘'):
            self.lbl_reloc.setText(colored(s, {'✔': OK, '⚠': WARN, '✘': BAD}[s[0]], True))

    def _on_finished(self, key, rc):
        if key != 'reloc':
            return
        if rc == 0:
            QTimer.singleShot(3000, lambda: self.map_view.set_candidate(None))
        elif rc == 2 and self.cands:
            lst = '　'.join(f'{i + 1}: ({c[0]:.1f}, {c[1]:.1f}) {c[3]:.2f}' for i, c in enumerate(self.cands))
            self.lbl_reloc.setText(self.lbl_reloc.text() + f'<br>候選（位置 分數）：{lst}')

    def gain_value(self, quiet=False):
        """ERPM 換算值（通訊和自走共用）。格式不對時回傳 None（quiet=False 會跳出提示）。"""
        try:
            gain = float(self.gain.text())
            if gain == 0 or not math.isfinite(gain):
                raise ValueError
        except ValueError:
            if not quiet:
                QMessageBox.warning(self, '換算值', '「② 雙車通訊」的 ERPM 換算值要是不為 0 的數字（例如 4614.0）。')
            return None
        return gain

    def start_v2v(self):
        gain = self.gain_value()
        if gain is None:
            return False
        self.cfg.setValue('gain', self.gain.text())
        # 字串參數 -> (名稱, 值)；數字參數直接寫
        strs = [('map_rx_dir', os.path.expanduser(RX_DIR))]
        nums = [('speed_to_erpm_gain', repr(gain))]
        if os.environ.get('V2V_PORT'):      # 測試用：指定 ESP32 的序列埠
            strs.append(('port', os.environ['V2V_PORT']))
        if self.map_info:
            strs.append(('map_file', self.map_info['pbstream']))
            if self.map_info['centerline']:
                strs.append(('centerline_csv', self.map_info['centerline']))
        else:
            self.log('gui', '⚠ 還沒選地圖：通訊會啟動（可以接收對方傳來的地圖），但不會送地圖指紋')
        if self.v2v_yaml is None:
            # 找不到設定檔（沒有 source）：退回原本的 launch，進階參數用不到
            cmd = ['ros2', 'launch', 'car_v2v', 'v2v.launch.py'] + [f'{k}:={v}' for k, v in strs + nums]
        else:
            if self.v2v_adv_box.isChecked():
                for key, w in self.v2v_adv.items():
                    self.cfg.setValue(f'v2v/{key}', w.value())
                    nums.append((key, repr(w.value())))
            # 直接跑節點（跟 v2v.launch.py 做的事一樣），才能從這裡覆蓋 v2v.yaml 的參數
            cmd = ['ros2', 'run', 'car_v2v', 'v2v_bridge', '--ros-args', '--params-file', self.v2v_yaml]
            for k, v in strs:
                cmd += ['-p', f'{k}:={ros_str(v)}']
            for k, v in nums:
                cmd += ['-p', f'{k}:={v}']
        self.used_map['v2v'] = self.map_path()
        return self.start('v2v', cmd)

    def one_key(self):
        if self.map_info is None:
            QMessageBox.warning(self, '沒有地圖', '先選一份地圖；還沒有的話到「② 雙車通訊」啟動通訊節點，請對方傳過來。')
            return
        if self.ros.hz('scan') < 1.0:
            QMessageBox.warning(self, '沒有雷達', '先啟動「1. 感測器」，等上方的「雷達」變綠。')
            return
        if self.lead_tab.on:
            QMessageBox.warning(self, '自走啟用中', '「一鍵」會重開定位和通訊。先取消「③ 自走」的啟用。')
            return

        def go():
            if self.start_loc():
                QTimer.singleShot(3000, lambda: self.relocalize(wait=40))
        self.restart('loc', go)
        self.restart('v2v', self.start_v2v)

    def estop(self):
        self.lead_tab.force_off('緊急停止')     # 先停用自走：lead_supervisor 會連送停車，之後不再發指令
        self.estop_until = time.monotonic() + 2.0
        # 自己啟動的自走程式已經停用，不算「別的程式」
        mine = {'drive_to_vesc_bridge'} if self.pm.is_running('lead') else set()
        others = [n for n in self.ros.cmd_publishers() if n not in mine]
        self.log('gui', '緊急停止：送出 ERPM = 0（2 秒）' + (
            f'。⚠ 還有其他程式在發馬達指令：{", ".join(others)}，要到它的終端把它停掉！' if others else ''))
        if others:
            QMessageBox.warning(self, '還有其他程式在控制馬達',
                                f'{", ".join(others)} 還在發 /commands/motor/speed。\n'
                                '這個 GUI 沒有啟動它，停不掉：請到它的終端按 Ctrl+C。')

    # ================================================================ 地圖
    def map_path(self):
        return self.map_info['pbstream'] if self.map_info else ''

    def refresh_maps(self, select=''):
        self.map_combo.blockSignals(True)
        self.map_combo.clear()
        items = find_maps()
        if select and os.path.isfile(select) and select not in [p for _, p in items]:
            items.insert(0, (f'[指定] {select}', select))
        for name, p in items:
            self.map_combo.addItem(name, p)
        idx = max(0, self.map_combo.findData(select)) if select else 0
        self.map_combo.setCurrentIndex(idx if items else -1)
        self.map_combo.blockSignals(False)
        self._on_map_selected()

    def browse_map(self):
        p, _ = QFileDialog.getOpenFileName(self, '選地圖', os.path.expanduser('~/maps'), 'Cartographer (*.pbstream)')
        if p:
            self.refresh_maps(p)

    def _on_map_selected(self, *_):
        p = self.map_combo.currentData()
        self.map_info = None
        self.map_view.clear_map()
        self.map_view.set_waypoints([])
        if not p:
            self.lbl_mapinfo.setText(colored('還沒有地圖。到「② 雙車通訊」啟動通訊節點，請對方把地圖傳過來。', WARN))
            return
        try:
            m = poses.find_map(p)
            g = GridMap.from_yaml(m['yaml'])
        except Exception as e:  # noqa: BLE001
            self.lbl_mapinfo.setText(colored(f'✘ 這份地圖不能用：{e}', BAD))
            return
        self.map_info = m
        self.cfg.setValue('map', m['pbstream'])
        self.map_view.set_map(np.ascontiguousarray(np.flipud(g.img)), g.res, g.ox, g.oy)
        txt = f'{m["pbstream"].replace(os.path.expanduser("~"), "~", 1)}<br>{g.w * g.res:.1f} × {g.h * g.res:.1f} m　'
        if m['centerline']:
            try:
                self.map_view.set_waypoints(load_csv_xy(m['centerline']))
            except OSError:
                pass
            txt += f'中心線 {os.path.basename(m["centerline"])}'
        else:
            txt += colored('沒有中心線（不會送賽道進度 / 前後距離）', WARN)
        self.mapinfo_txt = txt
        self.lbl_mapinfo.setText(txt)
        if hasattr(self, 'lead_tab'):
            self.lead_tab.refresh_centerline()

    def use_received(self):
        d = self.ros.latest('/v2v/map_xfer') or {}
        dest = d.get('dest')
        pbs = glob.glob(os.path.join(glob.escape(dest), '*.pbstream')) if dest else []
        if not pbs:
            QMessageBox.warning(self, '找不到', '找不到剛收到的地圖。按「重新整理」從清單選。')
            return
        v = self.ros.vesc()
        if v is not None and abs(v[1]) > 300:
            QMessageBox.warning(self, '車子在動', '換地圖要重新定位，車子要靜止。')
            return
        self.refresh_maps(pbs[0])
        self.btn_use.setEnabled(False)
        self.one_key()

    def send_map(self):
        if self.map_info is None:
            QMessageBox.warning(self, '沒有地圖', '先選一份地圖。')
            return
        if self.ros.latest('/v2v/link', 2.5) is None:
            QMessageBox.warning(self, '通訊沒開', '先啟動通訊節點。')
            return
        if self._ask(f'把 {os.path.basename(self.map_info["pbstream"])}（含 .pgm / .yaml / 中心線）傳給對方？\n'
                     '兩台車都要靜止，傳完之前不要開車。'):
            self.ros.send_map(self.map_info['pbstream'])

    def send_text(self):
        t = self.txt.text().strip()
        if not t:
            return
        if self.ros.latest('/v2v/link', 2.5) is None:
            self.txt_log.appendPlainText('（通訊節點沒有在跑，沒有送出）')
            return
        self.ros.send_text(t)
        self.txt.clear()

    # ================================================================ 定時更新
    @staticmethod
    def _badge(label, text, ok):
        color = '#1e8449' if ok is True else ('#b9770e' if ok is None else '#7b241c')
        label.setText(text)
        label.setStyleSheet(f'font-size: 14px; padding: 4px 10px; border-radius: 6px; background: {color}; color: white;')

    def _tick(self):
        self.n += 1
        now = time.monotonic()
        if now < self.estop_until:
            self.ros.stop_motor()
        self.lead_tab.tick(self.n)
        for item in list(self.pending):
            cond, action, deadline = item
            if cond():
                self.pending.remove(item)
                action()
            elif now > deadline:
                self.pending.remove(item)
                self.log('gui', '⚠ 等舊程序停止逾時，沒有重新啟動')

        pose = self.ros.lookup('map', 'base_link')
        fresh = pose is not None and pose[3] < 1.0
        self.map_view.set_pose(pose[:3] if fresh else None)
        opp = self.ros.latest('/v2v/opponent', 1.0)
        link = self.ros.latest('/v2v/link', 2.5)
        if opp and opp.get('pose_valid') and opp.get('map_match') is not False and link and link.get('peer_alive'):
            self.map_view.set_opponent((opp['x'], opp['y'], opp['yaw']), f'對方 #{opp.get("car_id")}')
        else:
            self.map_view.set_opponent(None)
        if self.n % 2 == 0:
            self.map_view.set_scan(self.ros.scan_in_map() if fresh else None)
        if self.n % 5:
            return

        v = self.ros.vesc()
        self._badge(self.badges['vesc'], f'VESC {v[0]:.1f} V' if v else 'VESC 離線', v is not None)
        hz = self.ros.hz('scan')
        self._badge(self.badges['scan'], f'雷達 {hz:.0f} Hz' if hz else '雷達 無資料', True if hz > 8 else (None if hz else False))
        hz = self.ros.hz('imu')
        self._badge(self.badges['imu'], f'IMU {hz:.0f} Hz' if hz else 'IMU 無資料', True if hz > 20 else (None if hz else False))
        if fresh:
            self._badge(self.badges['loc'], f'定位 ({pose[0]:.2f}, {pose[1]:.2f}) {math.degrees(pose[2]):.0f}°', True)
        else:
            self._badge(self.badges['loc'], '定位 無' if pose is None else f'定位 過期 {pose[3]:.0f}s',
                        None if self.pm.is_running('loc') else False)
        if self.map_info is not None:
            stale = [TITLES[k] for k in ('loc', 'v2v', 'lead')
                     if self.pm.is_running(k) and self.used_map.get(k) != self.map_info['pbstream']]
            self.lbl_mapinfo.setText(self.mapinfo_txt + ('<br>' + colored(
                f'{"、".join(stale)}還在用別份地圖：按「一鍵」重新啟動才會換過來（自走要自己停止再啟動）',
                WARN, True) if stale else ''))
        self._update_v2v(link, opp)
        self.lead_tab.update_status(self.ros.latest('/lead/status', 1.0))
        for kind, d in self.ros.pop_events():
            self._on_event(kind, d)

    def _update_v2v(self, link, o):
        L, M, O = self.link, self.mapg, self.opp
        if link is None:
            self._badge(self.badges['v2v'], '雙車 未啟動', None if not self.pm.is_running('v2v') else False)
            self._badge(self.badges['map'], '地圖 —', None)
            for lab in list(L.values()) + list(M.values()) + list(O.values()):
                lab.setText('—')
            self.lbl_match.setText(colored('通訊節點沒有在跑', GRAY))
            return
        alive = bool(link.get('peer_alive'))
        self._badge(self.badges['v2v'], f'雙車 連線 {link.get("rssi")} dBm' if alive else '雙車 對方離線', alive)
        L['usb'].setText(f'{colored("已連接", OK)}　#{link.get("my_id")}　{link.get("my_mac")}　頻道 {link.get("channel")}'
                         if link.get('usb_connected') else colored('✘ 沒有接上（USB 有插嗎？）', BAD, True))
        L['peer'].setText(f'{colored("在線", OK, True)}　#{link.get("peer_id")}　{link.get("peer_mac")}' if alive
                          else colored('離線（對方的通訊節點有開嗎？頻道 / 隊伍代號一樣嗎？）', WARN))
        gap = link.get('rx_gap_max_ms')
        L['quality'].setText(f'{link.get("rssi")} dBm　{link.get("rx_hz")} Hz　掉包 {link.get("loss_pct")}%　'
                             f'來回 {link.get("rtt_ms")} ms　最久間隔 {gap} ms' if alive else '—')
        v = self.ros.vesc()
        src = {'odom': '/odom', 'core': 'VESC 轉速換算'}.get(link.get('speed_src'), link.get('speed_src') or '沒有來源')
        try:
            mps = v[1] / float(self.gain.text()) if v else None
        except (ValueError, ZeroDivisionError):
            mps = None
        spd = '' if mps is None else f'{mps:+.2f} m/s　'
        neg = '' if mps is None or mps > -0.05 else '　' + colored(
            '車速是負的：對方會把這台當成靜止。往前開時要是正的，把換算值改成相反的正負號再重開通訊', BAD, True)
        L['speed'].setText(f'{spd}來源：{src}{neg}' if link.get('speed_src') else colored(
            '沒有車速來源（VESC 有開嗎？）：對方會把這台當成沒有對手而停車', WARN))
        if 'ego_pose_valid' not in link:
            L['ego'].setText('—')
        elif link.get('pose_hold'):
            L['ego'].setText(colored('定位剛跳過（重定位），暫停送位置 1 秒', WARN, True))
        elif not link['ego_pose_valid']:
            L['ego'].setText(colored('沒有送位置（定位還沒好）：對方看不到這台', WARN))
        elif link.get('ego_s') is None:
            L['ego'].setText(colored('有位置', OK) + '　' + colored('沒有賽道進度（地圖沒有中心線）', WARN))
        else:
            d = link.get('ego_d') or 0.0
            L['ego'].setText(f'{colored("正常", OK)}　s = {link["ego_s"]:.2f} m　離中心線 {d * 100:+.0f} cm')
        es = link.get('ego_state')
        L['state'].setText(EGO_STATE_ZH.get(es, str(es)) + colored('（由「③ 自走」決定，對方只會顯示）', GRAY))

        me = link.get('map_id')
        M['me'].setText(f'{os.path.basename(link.get("map_file") or "")}　指紋 {me}' if me
                        else colored('沒有設定（選地圖後重新啟動通訊）', WARN))
        if not alive or o is None:
            M['peer'].setText('—')
            M['cl'].setText('—')
            self.lbl_match.setText(colored('沒有對方的資料', GRAY))
            self._badge(self.badges['map'], '地圖 —', None)
            for lab in O.values():
                lab.setText('—')
        else:
            peer = o.get('map_id')
            M['peer'].setText(f'指紋 {peer}' if peer else colored(
                '對方沒有送地圖資訊' + ('' if o.get('new_proto') else '（對方是舊版程式）'), WARN))
            cm, mm = o.get('cl_match'), o.get('map_match')
            M['cl'].setText(colored('一致', OK) if cm else (
                colored('不一致：前後距離不能用', BAD, True) if cm is False else colored('無法比對', GRAY)))
            if mm:
                self.lbl_match.setText(colored('✔ 兩台是同一份地圖', OK, True))
            elif mm is False:
                self.lbl_match.setText(colored('✘ 兩台的地圖不一樣！對方的位置不能用', BAD, True))
            else:
                self.lbl_match.setText(colored('無法比對地圖（有一台沒有地圖資訊）', WARN, True))
            self._badge(self.badges['map'], '地圖 一致' if mm else ('地圖 不一致' if mm is False else '地圖 ?'),
                        True if mm else (False if mm is False else None))
            ps = o.get('state')
            O['state'].setText(colored(PEER_STATE_ZH.get(ps, str(ps)), '#3498db' if ps == 3 else OK, True))
            O['pose'].setText(f'({o["x"]:.2f}, {o["y"]:.2f})　{math.degrees(o["yaw"]):.0f}°' if o.get('pose_valid')
                              else colored('對方還沒定位', WARN))
            O['v'].setText(f'{o["v"]:.2f} m/s' if o.get('speed_valid') else colored('無效', WARN))
            g = o.get('gap')
            O['track'].setText(f's = {o["s"]:.2f} m　第 {o["lap"]} 圈　' + (
                '' if g is None else f'對方在{"前" if g >= 0 else "後"}方 {abs(g):.2f} m')
                if o.get('track_valid') else colored('無效（對方沒有中心線或沒定位）', GRAY))
            O['age'].setText(f'{o.get("age_ms")} ms')

    def _on_event(self, kind, d):
        ts = datetime.datetime.now().strftime('%H:%M:%S')
        if kind == 'recv':
            self.txt_log.appendPlainText(f'{ts} ← #{d.get("from_id")}: {d.get("text")}')
        elif kind == 'status':
            mark = {'sent': '→', 'acked': '✓', 'failed': '✗'}.get(d.get('status'), d.get('status'))
            rtt = f'（{d["rtt_ms"]} ms）' if d.get('rtt_ms') is not None else ''
            self.txt_log.appendPlainText(f'{ts} {mark} {d.get("text")}{rtt}')
        elif kind == 'xfer':
            role = '傳送' if d.get('role') == 'tx' else '接收'
            st, name = d.get('state'), d.get('name', '')
            self.bar.setValue(int(10 * d.get('pct', 0)))
            if st == 'done':
                self.lbl_xfer.setText(colored(f'✔ {role}完成：{name}' + (
                    f'　已存到 {RX_DIR}/{os.path.basename(d["dest"].rstrip("/"))}' if d.get('dest') else ''), OK, True))
                self.lbl_xfer.setToolTip(d.get('dest') or '')
                if d.get('role') == 'rx' and d.get('dest') and d['dest'] != self.xfer_seen:
                    self.xfer_seen = d['dest']
                    self.btn_use.setEnabled(True)
                    self.log('gui', f'收到地圖包 {name}：到「② 雙車通訊」按「改用剛收到的地圖」')
                    if self.map_info is None:
                        self.refresh_maps()
            elif st == 'failed':
                self.lbl_xfer.setText(colored(f'✘ {role}失敗：{d.get("error")}', BAD, True))
            else:
                zh = {'packing': '打包中…', 'offering': '等待對方回應…', 'sending': '傳送中',
                      'verifying': '核對中…', 'receiving': '接收中'}
                self.lbl_xfer.setText(f'{role} {name}：{zh.get(st, st)} {d.get("pct", 0):.0f}%')

    # ================================================================ 關閉
    def closeEvent(self, e):
        running = [TITLES[k] for k in self.pm.running_keys()]
        if running and not self._ask(f'還在執行：{"、".join(running)}。\n關閉視窗會把它們一起停止，確定嗎？'):
            e.ignore()
            return
        self.lead_tab.force_off('關閉視窗')
        self.timer.stop()
        self.pm.stop_all()
        self.pm.wait_all(12.0)
        self.ros.shutdown()
        e.accept()


def main():
    app = QApplication(sys.argv)
    w = Console()
    w.show()
    code = app.exec_()
    sys.exit(code)


if __name__ == '__main__':
    main()
