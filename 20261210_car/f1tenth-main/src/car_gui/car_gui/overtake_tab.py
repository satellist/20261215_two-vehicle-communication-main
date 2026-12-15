"""「⑨ 超車」分頁：超車策略（overtaking_ros2 + car_overtake）的啟動、狀態與視覺化。

- 啟動 / 停止整套超車節點（選地圖資產、速度上限）
- 地圖資產跟著視窗上方的「目前地圖」自動選（該地圖上次選的 → 最新建的）；
  「建立超車資產」按鈕用目前地圖 + ⑤ 的路徑 CSV 跑 build_overtake_map，存到 map/overtake_maps/，建完自動選取
- 前置條件檢查：定位、VESC 速度、雙車通訊
- 「啟用控制車子」開關：打開時 GUI 每 0.2 秒送 /overtake/enable=True，安全仲裁才把指令送到 /drive；
  關掉、按緊急停止、GUI 關閉或當掉（0.5 秒沒送）都會停用
- 狀態：決策模式、原因、目標速度、實際輸出、與對手的距離 / 相對速度
- 候選路徑表 + 右邊地圖上畫出 5 條候選（綠 = 可行、紅虛線 = 排除）和選中的路徑（洋紅）
- 錄製 ros bag：把超車相關 topic 錄到 <工作區上一層>/bags/，可勾選「跟超車系統一起開始 / 結束」
"""
import glob
import json
import math
import os
import re
import shutil
import threading
import time

from PyQt5.QtCore import QSettings, Qt, QTimer
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
    QMessageBox, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)
from std_msgs.msg import Bool, String

try:
    from overtaking_msgs.msg import CandidatePaths, RelativeState, TargetPath
except ImportError:  # 沒建置超車套件時，分頁顯示說明
    CandidatePaths = RelativeState = TargetPath = None

OK, WARN, BAD, GRAY = '#1e8449', '#b9770e', '#c0392b', '#888'
MODE_STYLE = {   # 決策模式 -> (中文, 顏色)
    'CRUISE': ('巡航', OK), 'FOLLOW': ('跟車', '#2e86c1'), 'PASS': ('超車中', '#8e44ad'),
    'RETURN': ('回正', '#16a085'), 'PACE': ('配速', '#2e86c1'), 'STOP': ('停止', BAD),
}
# 常見原因的中文說明（其他原樣顯示）
REASON_ZH = {
    'waiting_for_map': '等待地圖資產',
    'waiting_for_relative_state': '等待相對狀態（relative_state 沒有輸出）',
    'stale_or_mismatched_state': '狀態過期或地圖不一致',
    'opponent_unavailable': '沒有對手資料（雙車通訊？）',
    'invalid_vehicle_measurement': '車輛量測無效（離開賽道範圍或速度異常）',
    'invalid_gap': '前後距離無效',
    'missing_or_invalid_rollout_feedback': '缺少轉向回授（overtake_inputs 有在跑嗎？）',
    'no_timely_plan': '這一輪沒有及時算完',
    'missing_or_stale_odometry:ego': '自車定位 / 速度過期',
    'missing_or_stale_odometry:opponent': '對手資料過期（雙車通訊）',
    'missing_or_stale_odometry:ego,opponent': '自車與對手資料都過期',
    'odometry_pair_skew': '兩車時間差太大',
}
CAND_STALE_S = 0.5

# 錄製 bag 的 topic：決策的輸入、5 條候選、決策結果、底盤指令、雙車通訊、定位與雷達
BAG_TOPICS = [
    '/overtaking/map_assets', '/overtaking/relative_state', '/overtaking/candidate_paths',
    '/overtaking/planning_policy', '/overtaking/target_path', '/overtaking/drive',
    '/overtaking/input/ego_odom', '/overtaking/input/opponent_odom', '/overtaking/input/steering',
    '/overtake/status', '/overtake/enable', '/drive', '/odom', '/sensors/core',
    '/v2v/opponent', '/v2v/peer_alive', '/v2v/link', '/v2v/ego_state',
    '/tf', '/tf_static', '/scan',
]


MODEL_WIDTH = 0.27      # 地圖資產內建的車寬（GUI 欄位的預設值）
MODEL_LENGTH = 0.51     # 內建的車長


def reason_zh(r):
    if not r:
        return ''
    return REASON_ZH.get(r, r)


def colored(text, color, bold=False):
    return f'<span style="color:{color};{"font-weight:bold;" if bold else ""}">{text}</span>'


def map_id_of(base):
    """跟 build_overtake_map 的預設 map_id 一樣：地圖檔名，非英數字元換成 _。"""
    return re.sub(r'[^A-Za-z0-9_]', '_', os.path.basename(base or ''))


def find_bundles(roots):
    """回傳 [(顯示名稱, maps_root, map_id, bundle_id)]：roots 底下所有 <map_id>/<bundle_id>/bundle.json。"""
    out = []
    for root in roots:
        for b in sorted(glob.glob(os.path.join(root, '*', '*', 'bundle.json'))):
            bundle_dir = os.path.dirname(b)
            map_id, bundle_id = os.path.basename(os.path.dirname(bundle_dir)), os.path.basename(bundle_dir)
            allowed = None
            try:
                with open(os.path.join(bundle_dir, 'planning.json')) as f:
                    allowed = json.load(f).get('planning_allowed')
            except (OSError, ValueError):
                pass
            tag = '' if allowed is None else ('' if allowed else '（planning_allowed=false）')
            out.append((f'{map_id}/{bundle_id}{tag}', root, map_id, bundle_id))
    return out


class OvertakeTab(QWidget):
    def __init__(self, win, ws, data_dir):
        super().__init__()
        self.win, self.ros, self.ws, self.data_dir = win, win.ros, ws, data_dir
        self.lock = threading.Lock()
        self.status = None        # (dict, t)
        self.cands = None         # (list, t)
        self.target = None        # (TargetPath, t)
        self.rel = None           # (RelativeState, t)
        self.bag_dir = os.path.join(os.path.dirname(os.path.abspath(data_dir)), 'bags')
        self.bag_path = None      # 目前（或上一次）錄的 bag 資料夾
        self.bag_started = None   # monotonic 時間
        self.bag_auto = False     # 這次錄製是跟著超車系統自動開始的
        self._stack_was_running = False
        node = self.ros.node
        node.create_subscription(String, '/overtake/status', self._on_status, 10)
        if CandidatePaths is not None:
            node.create_subscription(CandidatePaths, '/overtaking/candidate_paths', self._on_cands, 1)
            node.create_subscription(TargetPath, '/overtaking/target_path', self._on_target, 1)
            node.create_subscription(RelativeState, '/overtaking/relative_state', self._on_rel, 1)
        self.pub_enable = node.create_publisher(Bool, '/overtake/enable', 10)
        self._cfg = QSettings('car_gui', 'car_gui')     # 記住車寬等設定，下次開 GUI 沿用
        self._build()
        self.timer = QTimer(self, timeout=self._tick, interval=200)
        self.timer.start()

    # ------------------------------------------------------------------ ROS（ROS 執行緒）
    def _on_status(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.status = (d, time.monotonic())

    def _on_cands(self, m):
        paths = [(p.candidate_id, p.target_d_m, p.sampled_valid and p.footprint_sampled_valid,
                  p.rejection_reason, [(q.x, q.y) for q in p.points]) for p in m.paths]
        with self.lock:
            self.cands = (paths, time.monotonic())

    def _on_target(self, m):
        with self.lock:
            self.target = (m, time.monotonic())

    def _on_rel(self, m):
        with self.lock:
            self.rel = (m, time.monotonic())

    # ------------------------------------------------------------------ UI
    def _build(self):
        v = QVBoxLayout(self)
        if CandidatePaths is None:
            v.addWidget(self.win._note('⚠ 找不到 overtaking_msgs。請先建置：\n'
                                       'colcon build --symlink-install --packages-up-to car_overtake'))

        # ---- 1. 啟動 ----
        g = QGroupBox('1. 超車系統')
        form = QFormLayout(g)
        self.cmb_map = QComboBox()
        self.cmb_map.activated.connect(self._on_bundle_picked)
        bt_r = QPushButton('重新整理')
        bt_r.clicked.connect(lambda: self.refresh_maps())
        hb = QHBoxLayout()
        hb.addWidget(self.cmb_map, 1)
        hb.addWidget(bt_r)
        form.addRow('地圖資產', hb)
        self.lbl_assets = QLabel()
        self.lbl_assets.setTextFormat(Qt.RichText)
        self.lbl_assets.setWordWrap(True)
        form.addRow(self.lbl_assets)
        self.btn_build = QPushButton('🛠 用目前地圖建立超車資產')
        self.btn_build.setToolTip('ros2 run car_overtake build_overtake_map --map-yaml <目前地圖>.yaml '
                                  '--centerline <⑤ 的路徑 CSV> --out-root map/overtake_maps')
        self.btn_build.clicked.connect(self.build_assets)
        form.addRow(self.btn_build)
        self.refresh_maps()
        self.sp_speed = QDoubleSpinBox()
        self.sp_speed.setRange(0.2, 3.0)
        self.sp_speed.setSingleStep(0.1)
        self.sp_speed.setValue(1.0)
        self.sp_speed.setSuffix(' m/s')
        form.addRow('速度上限', self.sp_speed)

        def spin(key, default, low, high, tip):
            sp = QDoubleSpinBox()
            sp.setDecimals(2)
            sp.setRange(low, high)
            sp.setSingleStep(0.01)
            sp.setSuffix(' m')
            sp.setValue(float(self._cfg.value('overtake/' + key, default)))
            sp.setToolTip(tip)
            sp.valueChanged.connect(lambda val, k=key: (self._cfg.setValue('overtake/' + k, val), self._show_clearance()))
            return sp
        self.sp_ego_w = spin('ego_width', MODEL_WIDTH, 0.15, 0.60, '本車最寬處（含輪胎）')
        self.sp_lead_w = spin('lead_width', MODEL_WIDTH, 0.15, 0.60, '前車最寬處（含輪胎）')
        self.sp_gap = spin('extra_gap', 0.15, 0.0, 0.40, '兩車車身之間另外保留的距離')
        self.sp_ego_off = spin('ego_center_offset', 0.17, -0.3, 0.5, '本車定位點（後輪軸中心）往前到車身中心的距離')
        self.sp_lead_off = spin('lead_center_offset', 0.0, -0.3, 0.5, '前車送來的定位點往前到它車身中心的距離')
        hb = QHBoxLayout()
        for label, sp in (('本車', self.sp_ego_w), ('前車', self.sp_lead_w)):
            hb.addWidget(QLabel(label))
            hb.addWidget(sp)
        form.addRow('車寬', hb)
        self.sp_ego_l = spin('ego_length', MODEL_LENGTH, 0.30, 0.80, '本車全長（含保險桿）')
        self.sp_lead_l = spin('lead_length', MODEL_LENGTH, 0.30, 0.80, '前車全長（含保險桿）')
        hb = QHBoxLayout()
        for label, sp in (('本車', self.sp_ego_l), ('前車', self.sp_lead_l)):
            hb.addWidget(QLabel(label))
            hb.addWidget(sp)
        form.addRow('車長', hb)
        self.lbl_clear = QLabel()
        hb = QHBoxLayout()
        hb.addWidget(self.sp_gap)
        hb.addWidget(self.lbl_clear, 1)
        form.addRow('兩車間距', hb)
        hb = QHBoxLayout()
        for label, sp in (('本車', self.sp_ego_off), ('前車', self.sp_lead_off)):
            hb.addWidget(QLabel(label))
            hb.addWidget(sp)
        form.addRow('定位點→車身中心', hb)
        self._show_clearance()
        form.addRow(self.win._row('overtake', self.start_stack,
                                  'ros2 launch car_overtake overtake.launch.py map_id:=… max_speed:=…'))
        form.addRow(self.win._note(
            '地圖資產會跟著上方「目前地圖」自動選，跟「定位」一定是同一張地圖。'
            '新地圖：④ 生成中心線 → ⑤ 確認方向 → 這裡按「建立超車資產」，建完自動選取。\n'
            '車寬、車長、間距、定位點修正：改完要「停止」再「啟動」超車系統才生效。'
            '還會擦撞就加大間距；都不超車就減小。'))
        v.addWidget(g)

        # ---- 2. 前置條件 ----
        g = QGroupBox('2. 前置條件')
        gl = QVBoxLayout(g)
        self.lbl_pre = QLabel('—')
        self.lbl_pre.setTextFormat(Qt.RichText)
        self.lbl_pre.setWordWrap(True)
        gl.addWidget(self.lbl_pre)
        v.addWidget(g)

        # ---- 3. 控制 ----
        g = QGroupBox('3. 控制車子')
        gl = QVBoxLayout(g)
        self.btn_enable = QPushButton('啟用：讓超車策略控制車子')
        self.btn_enable.setCheckable(True)
        self.btn_enable.setMinimumHeight(48)
        self.btn_enable.toggled.connect(self._on_enable_toggled)
        self._style_enable(False)
        gl.addWidget(self.btn_enable)
        gl.addWidget(self.win._note(
            '沒啟用時超車策略只會計算和顯示，不會動車子（可以先用手推車子看決策對不對）。'
            '按 Esc / 緊急停止、關閉視窗、雙車通訊斷線都會讓車停下。'))
        v.addWidget(g)

        # ---- 錄製 ros bag ----
        g = QGroupBox('錄製 ros bag（事後分析用）')
        gl = QVBoxLayout(g)
        gl.addWidget(self.win._row('bag', self.start_bag, 'ros2 bag record -o <bags>/overtake_<時間> <超車相關 topic>'))
        self.chk_bag_auto = QCheckBox('啟動超車系統時自動開始錄製、超車系統停止時自動結束')
        self.chk_bag_auto.setChecked(self._cfg.value('overtake/bag_auto', 'false') in ('true', True))
        self.chk_bag_auto.toggled.connect(lambda on: self._cfg.setValue('overtake/bag_auto', on))
        gl.addWidget(self.chk_bag_auto)
        self.lbl_bag = QLabel()
        self.lbl_bag.setTextFormat(Qt.RichText)
        self.lbl_bag.setWordWrap(True)
        self.lbl_bag.setTextInteractionFlags(Qt.TextSelectableByMouse)
        gl.addWidget(self.lbl_bag)
        gl.addWidget(self.win._note(
            f'存到 {self.bag_dir}/overtake_<日期_時間>。按「停止」才會正常收尾（GUI 送 Ctrl+C）；'
            '關閉視窗或「全部關閉」也會自動停止。\n'
            '事後在終端 source 工作區後：ros2 bag info <資料夾> 看內容；ros2 bag play <資料夾> 播放，'
            '用 RViz2 或 Foxglove 看。播放時不要開著超車系統（會發同名 topic）。'))
        v.addWidget(g)

        # ---- 4. 狀態 ----
        g = QGroupBox('4. 決策狀態（地圖：綠 = 可行候選、紅虛線 = 排除、洋紅 = 選中）')
        gl = QVBoxLayout(g)
        self.lbl_mode = QLabel('—')
        self.lbl_mode.setAlignment(Qt.AlignCenter)
        self.lbl_mode.setMinimumHeight(44)
        gl.addWidget(self.lbl_mode)
        grid = QFormLayout()
        self.l_reason, self.l_speed, self.l_out, self.l_gap, self.l_rel, self.l_block = (
            QLabel('—') for _ in range(6))
        for lb in (self.l_reason, self.l_speed, self.l_out, self.l_gap, self.l_rel, self.l_block):
            lb.setTextFormat(Qt.RichText)
            lb.setWordWrap(True)
        grid.addRow('原因', self.l_reason)
        grid.addRow('目標速度', self.l_speed)
        grid.addRow('送到車上', self.l_out)
        grid.addRow('與對手距離', self.l_gap)
        grid.addRow('相對速度', self.l_rel)
        grid.addRow('仲裁', self.l_block)
        gl.addLayout(grid)
        self.tbl = QTableWidget(5, 3)
        self.tbl.setHorizontalHeaderLabels(['橫向偏移', '可行', '排除原因'])
        self.tbl.setVerticalHeaderLabels([f'#{i}' for i in range(1, 6)])
        self.tbl.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.tbl.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl.setMaximumHeight(190)
        gl.addWidget(self.tbl)
        v.addWidget(g)
        v.addStretch(1)

    def _style_enable(self, on):
        if on:
            self.btn_enable.setText('■ 超車策略控制中（按一下停用）')
            self.btn_enable.setStyleSheet('QPushButton{background:#8e44ad;color:white;font-size:16px;'
                                          'font-weight:bold;border-radius:8px;}')
        else:
            self.btn_enable.setText('▶ 啟用：讓超車策略控制車子')
            self.btn_enable.setStyleSheet('font-size:16px;font-weight:bold;')

    def _maps_root(self):
        # 只列這台 Jetson 用 build_overtake_map 建的資產（overtaking_ros2 附帶的地圖是別台電腦建的，
        # 浮點指紋對不上，在這裡載入不了）
        return os.path.join(self.data_dir, 'overtake_maps')

    def _want_id(self):
        return map_id_of(getattr(self.win, 'current_map', ''))

    @staticmethod
    def _matches(map_id, want):
        """同一張地圖建的資產：map_id 一樣，或是 <地圖>_xxx（例如手動加 --map-id 的 _cw 版本）。"""
        return bool(want) and (map_id == want or map_id.startswith(want + '_'))

    def has_bundle_for(self, base):
        want = map_id_of(base)
        return any(self._matches(m, want) for _, _, m, _ in find_bundles([self._maps_root()]))

    def refresh_maps(self, newest=False):
        """重列資產並自動選目前地圖的：上次在這張地圖選的 → 最新建的。newest=True 直接選最新的。"""
        want = self._want_id()
        self.cmb_map.clear()
        bundles = find_bundles([self._maps_root()])
        for name, root, map_id, bundle_id in bundles:
            self.cmb_map.addItem(name, (root, map_id, bundle_id))

        def mtime(i):
            root, map_id, bundle_id = self.cmb_map.itemData(i)
            try:
                return os.path.getmtime(os.path.join(root, map_id, bundle_id, 'bundle.json'))
            except OSError:
                return 0.0

        mine = [i for i in range(self.cmb_map.count()) if self._matches(self.cmb_map.itemData(i)[1], want)]
        pick = -1
        saved = str(self._cfg.value('overtake/bundle/' + want, '') or '') if want else ''
        if saved and not newest:
            pick = next((i for i in mine if '/'.join(self.cmb_map.itemData(i)[1:]) == saved), -1)
        if pick < 0 and mine:
            exact = [i for i in mine if self.cmb_map.itemData(i)[1] == want]
            pick = max(exact or mine, key=lambda i: (mtime(i), i))
        self.cmb_map.setCurrentIndex(pick)   # 目前地圖沒有資產就不選（避免拿別張地圖的資產去跑）
        if pick >= 0 and newest:
            self._remember(pick)
        if not want:
            self.lbl_assets.setText('')
        elif pick >= 0:
            self.lbl_assets.setText(colored(f'✔ 目前地圖「{want}」用 {self.cmb_map.itemText(pick)}', OK))
        else:
            self.lbl_assets.setText(colored(f'✘ 目前地圖「{want}」還沒有超車資產，請按下面的「建立超車資產」', BAD, True))

    def _remember(self, i):
        want = self._want_id()
        if want and i >= 0:
            self._cfg.setValue('overtake/bundle/' + want, '/'.join(self.cmb_map.itemData(i)[1:]))
            self._cfg.sync()

    def _on_bundle_picked(self, i):
        data = self.cmb_map.itemData(i)
        if data is None:
            return
        want = self._want_id()
        if want and not self._matches(data[1], want):
            ok = self.win._ask(f'選的資產「{data[1]}」看起來不是目前地圖「{want}」建的。\n'
                               '超車資產跟定位必須是同一張地圖（同一個原點），確定要用嗎？')
            if not ok:
                self.refresh_maps()
                return
        self._remember(i)
        self.lbl_assets.setText(colored(f'✔ 目前地圖「{want}」用 {self.cmb_map.itemText(i)}', OK))
        self.win.update_map_status()

    def build_assets(self):
        if self.win.pm.is_running('overtake_build'):
            return
        base = getattr(self.win, 'current_map', '')
        yaml_path = base + '.yaml'
        csv = self.win.auto_csv.text()
        if not base or not os.path.isfile(yaml_path):
            QMessageBox.warning(self, '找不到地圖', f'找不到目前地圖的 .yaml：\n{yaml_path}')
            return
        if not os.path.isfile(csv):
            QMessageBox.warning(self, '找不到路徑', f'「⑤ 自走」的路徑 CSV 不存在：\n{csv}\n\n先到「④ 路徑」生成中心線。')
            return
        want = map_id_of(base)
        if not self.win._ask(f'用目前地圖建立新的超車資產？\n\n地圖：{yaml_path}\n路徑：{csv}\n\n'
                             '路徑的前兩點決定起點和行駛方向，要跟「⑤ 自走」實際開的方向一樣'
                             '（方向反了先在 ⑤ 按「反轉路徑方向」）。\n'
                             f'會存到 {self._maps_root()}/{want}/v<下一號>，舊的版本保留。\n'
                             '要跑一段時間，進度看右下的輸出訊息。'):
            return
        cmd = ['ros2', 'run', 'car_overtake', 'build_overtake_map', '--map-yaml', yaml_path,
               '--centerline', csv, '--out-root', self._maps_root(), '--map-id', want]
        if self.win.start_ros('overtake_build', cmd):
            self.btn_build.setEnabled(False)
            self.btn_build.setText('建立中…（看輸出訊息）')
            self.win.log_filter.setCurrentIndex(self.win.log_filter.findData('overtake_build'))

    def on_build_finished(self, rc):
        self.btn_build.setEnabled(True)
        self.btn_build.setText('🛠 用目前地圖建立超車資產')
        if rc == 0:
            self.refresh_maps(newest=True)
            self.win.log('overtake_build', f'✅ 超車資產建好了，已選 {self.cmb_map.currentText()}')
        else:
            self.win.log('overtake_build', '❌ 建立超車資產失敗，請看上面的訊息')

    # ------------------------------------------------------------------ 動作
    def _show_clearance(self):
        if not hasattr(self, 'lbl_clear') or not hasattr(self, 'sp_lead_off'):
            return
        # 跟 car_overtake/decision_node.py 一樣：每台車是三個圓盤，半徑 = hypot(車長 / 6, 車寬 / 2)
        radius = lambda length, width: math.hypot(length.value() / 6, width.value() / 2)   # noqa: E731
        centre = (radius(self.sp_ego_l, self.sp_ego_w) + radius(self.sp_lead_l, self.sp_lead_w)
                  + self.sp_gap.value() + 0.04)
        self.lbl_clear.setText(f'→ 並排時兩車中心至少相距 {centre:.2f} m')

    def start_stack(self):
        data = self.cmb_map.currentData()
        if data is None:
            self.win.log('overtake', '⚠ 沒有地圖資產可用')
            return
        root, map_id, bundle_id = data
        cmd = ['ros2', 'launch', 'car_overtake', 'overtake.launch.py', f'maps_root:={root}',
               f'map_id:={map_id}', f'bundle_id:={bundle_id}', f'max_speed:={self.sp_speed.value():.2f}',
               f'pair_clearance:={self.sp_gap.value():.2f}',
               f'ego_length:={self.sp_ego_l.value():.2f}', f'ego_width:={self.sp_ego_w.value():.2f}',
               f'lead_length:={self.sp_lead_l.value():.2f}', f'lead_width:={self.sp_lead_w.value():.2f}',
               f'ego_center_offset:={self.sp_ego_off.value():.2f}',
               f'opponent_center_offset:={self.sp_lead_off.value():.2f}']
        sha = self._bundle_sha(root, map_id, bundle_id)
        if sha:
            cmd.append(f'manifest_sha256:={sha}')
        if self.win.start_ros('overtake', cmd) and self.chk_bag_auto.isChecked():
            self.start_bag(auto=True)

    def start_bag(self, auto=False):
        if self.win.pm.is_running('bag'):
            return
        try:
            os.makedirs(self.bag_dir, exist_ok=True)
        except OSError as e:
            self.win.log('bag', f'⚠ 無法建立資料夾 {self.bag_dir}：{e}')
            return
        free_gb = shutil.disk_usage(self.bag_dir).free / 1e9
        if free_gb < 1.0:
            self.win.log('bag', f'⚠ 磁碟剩 {free_gb:.1f} GB，空間不足，不錄製')
            return
        path = os.path.join(self.bag_dir, time.strftime('overtake_%Y%m%d_%H%M%S'))
        if self.win.start_ros('bag', ['ros2', 'bag', 'record', '-o', path, *BAG_TOPICS]):
            self.bag_path, self.bag_started, self.bag_auto = path, time.monotonic(), auto
            self.win.log('bag', f'● 開始錄製：{path}（磁碟剩 {free_gb:.1f} GB）')

    @staticmethod
    def _bundle_sha(root, map_id, bundle_id):
        """build_overtake_map 會在 bundle 旁邊放 <bundle_id>.sha256，有就帶入。"""
        p = os.path.join(root, map_id, bundle_id + '.sha256')
        try:
            with open(p) as f:
                return f.read().split()[0]
        except (OSError, IndexError):
            return ''

    def _on_enable_toggled(self, on):
        if on:
            problem = ''
            if not self.win.pm.is_running('overtake'):
                problem = '超車系統沒有在執行，先按上面的「啟動」。'
            elif self.win.pm.is_running('pursuit'):
                problem = '「⑤ 自走」的 Pure Pursuit 正在執行，兩個控制器會搶 /drive。請先停止自走。'
            elif self.win.chk_kb.isChecked() or self.win.pm.is_running('joy'):
                problem = '鍵盤 / 搖桿搖操正在使用中，請先關閉。'
            if problem:
                self.btn_enable.blockSignals(True)
                self.btn_enable.setChecked(False)
                self.btn_enable.blockSignals(False)
                self.win.log('overtake', '⚠ 無法啟用：' + problem)
                self.win.statusBar().showMessage(problem, 5000)
                return
            self.win.log('overtake', '▶ 超車策略開始控制車子')
        else:
            self.pub_enable.publish(Bool(data=False))
            self.win.log('overtake', '■ 超車策略停止控制')
        self._style_enable(on)

    def disable(self):
        """緊急停止 / 關閉視窗時呼叫。"""
        if self.btn_enable.isChecked():
            self.btn_enable.setChecked(False)
        for _ in range(3):
            self.pub_enable.publish(Bool(data=False))

    # ------------------------------------------------------------------ 畫面（Qt 執行緒）
    def _tick(self):
        now = time.monotonic()
        running = self.win.pm.is_running('overtake')
        bag_running = self.win.pm.is_running('bag')
        if self._stack_was_running and not running and bag_running and self.bag_auto:
            self.win.pm.stop('bag')
            self.win.log('bag', '■ 超車系統已停止，自動結束錄製')
        self._stack_was_running = running
        self._update_bag(now, bag_running)
        if self.btn_enable.isChecked():
            if running:
                self.pub_enable.publish(Bool(data=True))
            else:
                self.disable()
                self.win.log('overtake', '⚠ 超車系統已停止，自動停用控制')

        with self.lock:
            status, cands, target, rel = self.status, self.cands, self.target, self.rel

        # 地圖
        fresh_c = cands is not None and now - cands[1] < CAND_STALE_S and running
        fresh_t = target is not None and now - target[1] < CAND_STALE_S and running
        tmsg = target[0] if fresh_t else None
        tpts = [(p.x, p.y) for p in tmsg.points] if tmsg is not None and tmsg.points else None
        mode = status[0].get('mode') if status and now - status[1] < 1.0 else None
        label = MODE_STYLE.get(mode, (mode or '', ''))[0]
        self.win.map_view.set_overtake(
            [(pts, ok) for _, _, ok, _, pts in cands[0]] if fresh_c else [], tpts, label)

        self._update_pre(now, running)
        if not self.isVisible():
            return
        self._update_status(status[0] if status and now - status[1] < 1.0 else None, running)
        self._update_rel(rel[0] if rel and now - rel[1] < 1.0 else None)
        self._update_table(cands[0] if fresh_c else None, tmsg.candidate_id if tmsg is not None else None)

    def _update_bag(self, now, running):
        if self.bag_path is None:
            self.lbl_bag.setText(colored('尚未錄製', GRAY))
            return
        size = 0
        try:
            for name in os.listdir(self.bag_path):
                size += os.path.getsize(os.path.join(self.bag_path, name))
        except OSError:
            pass
        if running:
            sec = int(now - self.bag_started)
            self.lbl_bag.setText(colored(f'● 錄製中 {sec // 60:02d}:{sec % 60:02d}　{size / 1e6:.1f} MB', BAD, True)
                                 + f'<br>{self.bag_path}')
        else:
            self.lbl_bag.setText(colored(f'上一次：{size / 1e6:.1f} MB', OK) + f'<br>{self.bag_path}')

    def _update_pre(self, now, running):
        pose = self.ros.robot_pose()
        v2v_ok = False
        v2v_tab = getattr(self.win, 'v2v_tab', None)
        if v2v_tab is not None:
            with v2v_tab.lock:
                alive = v2v_tab.alive
            v2v_ok = bool(alive and alive[0] and now - alive[1] < 1.0)
        items = [
            ('定位 TF', pose is not None and pose[3] < 1.0),
            ('VESC', self.ros.vesc_state()[0]),
            ('雙車通訊（對方在線）', v2v_ok),
        ]
        items.append(('超車系統', running))
        self.lbl_pre.setText('　'.join(colored(('✔ ' if ok else '✘ ') + name, OK if ok else BAD)
                                       for name, ok in items))

    def _update_status(self, d, running):
        if d is None:
            self.lbl_mode.setText('超車系統沒有在執行' if not running else '等待決策…')
            self.lbl_mode.setStyleSheet(f'font-size:20px;font-weight:bold;color:white;background:{GRAY};'
                                        'border-radius:6px;')
            for lb in (self.l_reason, self.l_speed, self.l_out, self.l_block):
                lb.setText('—')
            return
        mode = d.get('mode')
        zh, color = MODE_STYLE.get(mode, (d.get('mode_zh') or '無資料', GRAY))
        ctrl = '　（控制中）' if d.get('enabled') else '　（只顯示，未控制車子）'
        self.lbl_mode.setText(zh + ctrl)
        self.lbl_mode.setStyleSheet(f'font-size:20px;font-weight:bold;color:white;background:{color};'
                                    'border-radius:6px;')
        self.l_reason.setText(reason_zh(d.get('reason')) or '—')
        ts = d.get('target_speed')
        self.l_speed.setText('—' if ts is None else f'{ts:.2f} m/s')
        if d.get('enabled'):
            st = d.get('cmd_steer', 0)      # /drive 的值：這台車正值 = 往右打
            side = '直行' if abs(st) < 0.01 else ('往右' if st > 0 else '往左')
            self.l_out.setText(f'速度 {d.get("cmd_speed", 0):.2f} m/s　轉向 {side} {abs(st):.3f} rad')
        else:
            self.l_out.setText(colored('未啟用（沒有送指令）', GRAY))
        blocked = d.get('blocked')
        self.l_block.setText(colored('⛔ 停車：' + blocked, BAD, True) if blocked else
                             (colored('正常', OK) if d.get('enabled') else '—'))

    def _update_rel(self, r):
        if r is None:
            self.l_gap.setText('—')
            self.l_rel.setText('—')
            return
        if r.opponent_status != RelativeState.TRACKED:
            self.l_gap.setText(colored(reason_zh(r.reason) or '沒有追蹤到對手', GRAY))
            self.l_rel.setText('—')
            return
        gap = r.delta_s_local_m
        self.l_gap.setText(colored(f'對手在前 {gap:.2f} m', '#3498db', True) if gap >= 0 else
                           colored(f'對手在後 {-gap:.2f} m', '#e67e22', True))
        rv = r.relative_speed_mps
        if not math.isfinite(rv):
            self.l_rel.setText('—')
        elif abs(rv) < 0.05:
            self.l_rel.setText('速度相同')
        else:
            self.l_rel.setText(f'{rv:+.2f} m/s（' + ('對手比較快' if rv > 0 else '我們比較快') + '）')

    def _update_table(self, cands, chosen):
        for row in range(5):
            if cands is None or row >= len(cands):
                for c in range(3):
                    self.tbl.setItem(row, c, QTableWidgetItem('—'))
                continue
            cid, d, ok, why, _ = cands[row]
            items = [QTableWidgetItem(f'{d:+.2f} m'), QTableWidgetItem('✔' if ok else '✘'),
                     QTableWidgetItem('' if ok else reason_zh(why))]
            for c, it in enumerate(items):
                if cid == chosen:
                    it.setBackground(Qt.magenta)
                    it.setForeground(Qt.white)
                self.tbl.setItem(row, c, it)
