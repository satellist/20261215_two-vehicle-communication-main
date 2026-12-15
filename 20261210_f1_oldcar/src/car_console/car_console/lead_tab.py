"""「③ 自走（前車）」分頁：這台車當前車，沿中心線自走，讓另一台車超車。

這個分頁只「啟動 / 停止」car_lead 的 launch、送啟用訊號和設定，控制邏輯都在 car_lead 套件：
    ros2 launch car_lead lead.launch.py centerline_csv:=… cruise_speed:=… …
        lead_bridge      /drive -> VESC（原本的 drive_to_vesc_bridge + 看門狗）
        pure_pursuit     car_control 原本的 Pure Pursuit（沒有改）
        lead_supervisor  啟用開關、安全檢查、速度策略

「啟用」是持續訊號（/lead/enable，每 0.1 秒送一次）：取消、按緊急停止、GUI 關掉或當掉、SSH 斷線，
車子都會在 0.5 秒內停下。
"""
import os

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QLineEdit, QMessageBox, QPushButton, QVBoxLayout, QWidget,
)

OK, WARN, BAD, GRAY, BLUE = '#2ecc71', '#f39c12', '#e74c3c', '#888', '#3498db'

# (鍵, 標籤, 預設, 最小, 最大, 步進, 小數位, 單位, 說明)
SPEED = [
    ('cruise_speed', '巡航速度', 0.5, 0.0, 1.5, 0.05, 2, ' m/s',
     '前車的速度。後車的建議：先用 0.5，之後最多 0.6（後車自己跑 0.8 ~ 1.0）。可以邊跑邊調。'),
    ('max_speed', '速度上限', 0.6, 0.1, 2.0, 0.05, 2, ' m/s',
     '硬上限，巡航速度不會超過它。改了要重新啟動自走程式。'),
    ('accel', '加速度上限', 0.3, 0.05, 2.0, 0.05, 2, ' m/s²', '起步、恢復巡航時每秒最多加多少速度。'),
    ('decel', '減速度上限', 0.5, 0.1, 3.0, 0.05, 2, ' m/s²',
     '降速、平順停車時每秒最多減多少速度。後車是用這台的車速往前預測的，不要太大（建議 0.5）。'
     '安全停車（障礙、定位失效）不受這個限制，會立刻停。'),
    ('lookahead', '前視距離', 0.5, 0.2, 2.0, 0.05, 2, ' m',
     'Pure Pursuit 的前視距離。太小會左右擺，太大會切彎。改了要重新啟動自走程式。'),
]
DUO = [
    ('yield_factor', '降速到巡航的', 0.7, 0.3, 1.0, 0.05, 2, ' 倍', '對方超車中時，速度降到巡航速度的幾成。'),
    ('yield_min_speed', '降速下限', 0.25, 0.0, 1.0, 0.05, 2, ' m/s', '再怎麼降也不低於這個速度。'),
    ('yield_gap_behind', '對方在後方', 2.5, 0.5, 10.0, 0.5, 1, ' m 內才降速', '沿中心線的距離。'),
    ('yield_gap_ahead', '對方超到前方', 1.0, 0.0, 5.0, 0.5, 1, ' m 內仍降速', '等對方回到中心線再恢復。'),
    ('yield_hold_s', '條件消失後再維持', 2.0, 0.0, 10.0, 0.5, 1, ' 秒', '避免速度來回切換。'),
    ('peer_lost_speed', '離線時降速到', 0.3, 0.0, 1.0, 0.05, 2, ' m/s', '只有「對方離線時」選「降速」才用到。'),
    ('peer_recover_s', '通訊恢復後確認', 1.0, 0.0, 5.0, 0.5, 1, ' 秒', '連續正常這麼久才回到巡航。'),
]
SAFE = [
    ('front_stop_dist', '前方障礙停車距離', 0.30, 0.0, 2.0, 0.05, 2, ' m',
     '雷達正前方這個距離內有東西就立刻停車。0 = 不用雷達防撞。從雷達算起，不是從車頭。'),
    ('front_half_angle_deg', '前方範圍', 12.0, 3.0, 45.0, 1.0, 0, ' °（左右各）', '改了要重新啟動自走程式。'),
    ('max_offtrack', '偏離中心線上限', 0.5, 0.0, 2.0, 0.05, 2, ' m', '離中心線超過就停車。0 = 不檢查。'),
    ('heading_max_deg', '車頭方向差上限', 100.0, 0.0, 180.0, 5.0, 0, ' °',
     '車頭跟中心線方向差超過就停車（車子放反了）。0 = 不檢查。改了要重新啟動自走程式。'),
    ('pose_max_age', '定位逾時', 0.3, 0.1, 2.0, 0.05, 2, ' 秒',
     '定位超過這麼久沒更新就停車。改了要重新啟動自走程式。'),
]
CHASSIS = [
    ('max_erpm', 'ERPM 上限', 6000.0, 500.0, 30000.0, 500.0, 0, '', '送給 VESC 的轉速上限。'),
    ('servo_left', '舵機 最左', 0.15, 0.0, 1.0, 0.005, 3, '', ''),
    ('servo_center', '舵機 中位', 0.50, 0.0, 1.0, 0.005, 3, '', '直走會偏的話調這個。'),
    ('servo_right', '舵機 最右', 0.85, 0.0, 1.0, 0.005, 3, '', ''),
    ('max_steering', '最大轉角', 0.42, 0.1, 0.8, 0.01, 2, ' rad', 'Pure Pursuit 和橋接用同一個值。'),
    ('wheelbase', '軸距', 0.33, 0.1, 1.0, 0.01, 2, ' m', ''),
    ('drive_timeout', '看門狗', 0.25, 0.1, 2.0, 0.05, 2, ' 秒', '橋接超過這麼久沒收到指令就送停車。'),
]
# 可以邊跑邊改（/lead/config）；其他的要重新啟動自走程式
LIVE = {'cruise_speed', 'accel', 'decel', 'yield_factor', 'yield_min_speed', 'yield_gap_behind',
        'yield_gap_ahead', 'yield_hold_s', 'peer_lost_speed', 'peer_recover_s', 'front_stop_dist',
        'max_offtrack'}
LOST_MODES = [('stop', '平順停車（雙車測試用）'), ('slow', '降速繼續走'), ('ignore', '不管（單車測試用）')]
PEER_STATE_ZH = {0: '巡航', 1: '跟車 / 準備超車', 2: '讓路', 3: '超車中', 4: '超車完成，回正', 255: '停止'}
MODE_COLOR = {'idle': GRAY, 'cruise': OK, 'yield': BLUE, 'peer_slow': WARN, 'peer_stop': WARN, 'blocked': BAD}
BTN_OFF = 'font-size: 16px; font-weight: bold; padding: 10px;'
BTN_ON = BTN_OFF + ' background: #1e8449; color: white;'


def colored(text, color, bold=False):
    return f'<span style="color:{color};{"font-weight:bold;" if bold else ""}">{text}</span>'


class LeadTab(QWidget):
    def __init__(self, console):
        super().__init__()
        self.con = console
        self.cfg = console.cfg
        self.on = False                # 「啟用」開關
        self.dirty = True              # 即時設定有變，要重送 /lead/config
        self.spins = {}
        self.started = {}              # 啟動自走程式時的參數（用來提醒哪些改了還沒生效）
        self._build()

    # ================================================================ 畫面
    def _spin(self, grid, row, col, spec):
        key, label, default, lo, hi, step, dec, suffix, tip = spec
        s = QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setSingleStep(step)
        s.setDecimals(dec)
        s.setSuffix(suffix)
        try:
            s.setValue(float(self.cfg.value(f'lead/{key}', default)))
        except (TypeError, ValueError):
            s.setValue(default)
        lab = QLabel(label if key in LIVE else label + ' ＊')
        for w in (lab, s):
            w.setToolTip(tip)
        s.valueChanged.connect(lambda _v, k=key: self._changed(k))
        grid.addWidget(lab, row, col)
        grid.addWidget(s, row, col + 1)
        self.spins[key] = s

    def _spin_group(self, title, specs, cols=2):
        g = QGroupBox(title)
        grid = QGridLayout(g)
        for i, spec in enumerate(specs):
            self._spin(grid, i // cols, (i % cols) * 2, spec)
        for c in range(cols):
            grid.setColumnStretch(c * 2 + 1, 1)
        return g, grid

    def _check(self, key, text, default, tip=''):
        c = QCheckBox(text)
        c.setChecked(str(self.cfg.value(f'lead/{key}', default)).lower() in ('true', '1'))
        c.setToolTip(tip)
        c.stateChanged.connect(lambda _s, k=key: self._changed(k))
        return c

    def _build(self):
        v = QVBoxLayout(self)

        # ---- 1. 路徑與速度
        g, grid = self._spin_group('1. 路徑與速度', SPEED)
        r = grid.rowCount()
        self.chk_map_cl = QCheckBox('用地圖附的中心線（建議：跟雙車通訊同一條）')
        self.chk_map_cl.setChecked(str(self.cfg.value('lead/use_map_centerline', 'true')).lower() == 'true')
        self.chk_map_cl.stateChanged.connect(self.refresh_centerline)
        grid.addWidget(self.chk_map_cl, r, 0, 1, 4)
        h = QHBoxLayout()
        self.csv = QLineEdit(self.cfg.value('lead/centerline_csv', ''))
        self.csv.setPlaceholderText('中心線 CSV（x,y）')
        self.btn_csv = QPushButton('瀏覽')
        self.btn_csv.clicked.connect(self.browse_csv)
        h.addWidget(self.csv, 1)
        h.addWidget(self.btn_csv)
        grid.addLayout(h, r + 1, 0, 1, 4)
        v.addWidget(g)

        # ---- 2. 雙車行為
        g, grid = self._spin_group('2. 雙車行為（對方 = 負責超車的後車）', DUO)
        r = grid.rowCount()
        self.chk_yield = self._check('yield_enable', '對方超車中時平順降速', 'true',
                                     '後車的狀態是「超車中」而且在附近時降速。只降速，不會橫向讓路：'
                                     '後車把這台當成沿中心線行駛來規劃路線。')
        self.chk_request = self._check('yield_on_request', '對方跟車（準備超車）時就先降速', 'false')
        grid.addWidget(self.chk_yield, r, 0, 1, 2)
        grid.addWidget(self.chk_request, r, 2, 1, 2)
        grid.addWidget(QLabel('對方離線 / 地圖不一致時'), r + 1, 0)
        self.lost = QComboBox()
        for key, name in LOST_MODES:
            self.lost.addItem(name, key)
        self.lost.setCurrentIndex(max(0, self.lost.findData(self.cfg.value('lead/peer_lost_mode', 'stop'))))
        self.lost.setToolTip('雙車測試一定要選「平順停車」：後車 0.5 秒沒收到這台的資料也會停。\n'
                             '單車先確認自走正常時選「不管」。')
        self.lost.currentIndexChanged.connect(lambda _i: self._changed('peer_lost_mode'))
        grid.addWidget(self.lost, r + 1, 1, 1, 3)
        v.addWidget(g)

        # ---- 3. 安全
        g, grid = self._spin_group('3. 安全（符合任一條件就立刻停車）', SAFE)
        r = grid.rowCount()
        self.chk_reverse = self._check('reverse_guard', '偵測到車子倒退就停車並鎖住 ＊', 'true',
                                       '指令往前、定位卻顯示在倒退 = ERPM 換算值的正負號反了。')
        grid.addWidget(self.chk_reverse, r, 0, 1, 4)
        v.addWidget(g)

        # ---- 4. 底盤
        g, grid = self._spin_group('4. 底盤（這台車的校正值；全部要重新啟動才生效）', CHASSIS, cols=3)
        r = grid.rowCount()
        self.chk_invert = self._check('invert_steering', '轉向左右相反', 'false', '架高測試時前輪打的方向反了就勾。')
        self.lbl_gain = QLabel('')
        self.lbl_gain.setTextFormat(Qt.RichText)
        grid.addWidget(self.chk_invert, r, 0, 1, 2)
        grid.addWidget(self.lbl_gain, r, 2, 1, 4)
        v.addWidget(g)

        # ---- 5. 啟動 / 啟用 / 狀態
        g = QGroupBox('5. 自走')
        gl = QVBoxLayout(g)
        gl.addWidget(self.con._row('lead', self.start, 'ros2 launch car_lead lead.launch.py …'))
        self.btn = QPushButton('啟用自走（車子會動）')
        self.btn.setCheckable(True)
        self.btn.setStyleSheet(BTN_OFF)
        self.btn.toggled.connect(self.set_on)
        gl.addWidget(self.btn)
        self.lbl_pending = QLabel('')
        self.lbl_pending.setWordWrap(True)
        self.lbl_pending.setTextFormat(Qt.RichText)
        gl.addWidget(self.lbl_pending)
        self.st = self.con._grid(gl, [('mode', '狀態'), ('cmd', '指令'), ('meas', '實測車速'),
                                      ('track', '賽道位置'), ('front', '正前方最近'), ('peer', '對方')])
        gl.addWidget(self.con._note(
            '順序：① 感測器、定位都正常 → ② 通訊啟動、兩台是同一份地圖 → 啟動自走程式 → 看「狀態」沒有紅字 → 啟用。'
            '第一次、改過底盤參數後，先把車子架高確認轉向方向和車速正負號。'
            '標 ＊ 的參數要重新啟動自走程式才生效，其他的可以邊跑邊調。'))
        v.addWidget(g)
        v.addStretch(1)
        self.refresh_centerline()

    # ================================================================ 參數
    def _changed(self, key):
        if key in LIVE or key in ('yield_enable', 'yield_on_request', 'peer_lost_mode'):
            self.dirty = True
        self._show_pending()

    def centerline(self):
        if self.chk_map_cl.isChecked():
            m = self.con.map_info
            return (m or {}).get('centerline') or ''
        return os.path.expanduser(self.csv.text().strip())

    def refresh_centerline(self, *_):
        """地圖換了、或切換「用地圖附的中心線」時更新顯示。"""
        use_map = self.chk_map_cl.isChecked()
        self.csv.setReadOnly(use_map)
        self.btn_csv.setEnabled(not use_map)
        if use_map:
            self.csv.setText(self.centerline() or '（這份地圖沒有附中心線）')
        self._show_pending()

    def browse_csv(self):
        start = os.path.dirname(self.csv.text()) or os.path.expanduser('~/maps')
        p, _ = QFileDialog.getOpenFileName(self, '選中心線', start, 'CSV (*.csv)')
        if p:
            self.csv.setText(p)
            self._show_pending()

    def values(self):
        d = {k: round(s.value(), 4) for k, s in self.spins.items()}
        d.update(yield_enable=self.chk_yield.isChecked(), yield_on_request=self.chk_request.isChecked(),
                 reverse_guard=self.chk_reverse.isChecked(), invert_steering=self.chk_invert.isChecked(),
                 peer_lost_mode=self.lost.currentData(), centerline_csv=self.centerline())
        return d

    def live_config(self):
        d = self.values()
        out = {k: d[k] for k in LIVE}
        out.update(yield_enable=d['yield_enable'], yield_on_request=d['yield_on_request'],
                   peer_lost_mode=d['peer_lost_mode'])
        out['cruise_speed'] = min(out['cruise_speed'], self.started.get('max_speed', d['max_speed']))
        return out

    def save(self):
        for k, val in self.values().items():
            self.cfg.setValue(f'lead/{k}', 'true' if val is True else 'false' if val is False else val)
        self.cfg.setValue('lead/use_map_centerline', 'true' if self.chk_map_cl.isChecked() else 'false')

    def _show_pending(self):
        """提醒：哪些參數改了但要重新啟動自走程式才生效。"""
        if not self.started or not self.con.pm.is_running('lead'):
            self.lbl_pending.setText('')
            return
        now = dict(self.values(), speed_to_erpm_gain=self.con.gain_value(quiet=True))
        names = {s[0]: s[1] for s in SPEED + DUO + SAFE + CHASSIS}
        names.update(reverse_guard='倒退偵測', invert_steering='轉向左右相反', centerline_csv='中心線',
                     speed_to_erpm_gain='ERPM 換算值')
        diff = [names.get(k, k) for k, val in now.items()
                if k not in LIVE and k not in ('yield_enable', 'yield_on_request', 'peer_lost_mode')
                and self.started.get(k) != val]
        self.lbl_pending.setText(colored(
            f'還沒生效（要停止再啟動自走程式）：{"、".join(diff)}', WARN, True) if diff else '')

    # ================================================================ 啟動 / 啟用
    def start(self):
        con = self.con
        if con.pm.is_running('lead'):
            return
        d = self.values()
        gain = con.gain_value()
        if gain is None:
            return
        csv = d['centerline_csv']
        if not csv or not os.path.isfile(csv):
            QMessageBox.warning(self, '沒有中心線', '找不到中心線 CSV。\n'
                                '到「① 啟動與定位」選一份有中心線的地圖（對方傳來的地圖包裡有），或取消勾選後自己指定。')
            return
        if not d['servo_left'] < d['servo_center'] < d['servo_right']:
            QMessageBox.warning(self, '舵機參數', '舵機參數要符合：最左 < 中位 < 最右。')
            return
        if d['cruise_speed'] > d['max_speed']:
            self.spins['cruise_speed'].setValue(d['max_speed'])
            d = self.values()
        names = con.ros.node_names()
        if 'pure_pursuit' in names:
            QMessageBox.warning(self, 'Pure Pursuit 已經在跑',
                                '別的終端已經開了 pure_pursuit。先把它停掉（Ctrl+C），不然會有兩個程式同時控制車子。')
            return
        start_bridge = True
        if 'drive_to_vesc_bridge' in names:
            if not con._ask('別的終端已經開了 drive_to_vesc_bridge。\n'
                            '按 Yes：沿用它（它沒有看門狗，底盤參數以它的為準）。\n'
                            '按 No：取消，先把它停掉再啟動（建議）。'):
                return
            start_bridge = False
        others = [n for n in con.ros.cmd_publishers() if n != 'drive_to_vesc_bridge']
        if others and not con._ask(f'{", ".join(others)} 正在發馬達指令（搖桿？）。\n'
                                   '它會跟自走搶馬達，建議先停掉。還是要啟動嗎？'):
            return
        if con.map_info and csv != con.map_info.get('centerline'):
            con.log('gui', '⚠ 自走用的中心線跟地圖附的不是同一條：送給對方的賽道進度 / 橫向偏移會對不上')
        self.save()
        self.started = dict(d, speed_to_erpm_gain=gain)
        args = dict(self.started, start_bridge=start_bridge)
        cmd = ['ros2', 'launch', 'car_lead', 'lead.launch.py']
        for k, val in args.items():
            cmd.append(f'{k}:={"true" if val is True else "false" if val is False else val}')
        con.used_map['lead'] = con.map_path()
        self.dirty = True
        if con.start('lead', cmd):
            con.log('gui', '自走程式啟動中。確認「狀態」沒有紅字後再按「啟用自走」。')
        self._show_pending()

    def set_on(self, on):
        if on and not self.on:
            if not self.con.pm.is_running('lead'):
                QMessageBox.warning(self, '還沒啟動', '先啟動上面的「自走」程式。')
                return self._uncheck()
            st = self.con.ros.latest('/lead/status', 1.0)
            if st is None:
                QMessageBox.warning(self, '還沒準備好', '自走程式還沒回報狀態，等幾秒再試。')
                return self._uncheck()
            d = self.values()
            lost = dict(LOST_MODES)[d['peer_lost_mode']]
            if not self.con._ask(
                    f'車子會沿中心線自己開，巡航 {d["cruise_speed"]:.2f} m/s。\n\n'
                    f'• 車頭朝中心線的方向（順時針），前方淨空\n'
                    f'• 對方離線時：{lost}\n'
                    f'• 隨時可以按「緊急停止」或取消這個按鈕\n\n確定啟用？'):
                return self._uncheck()
            self.on = True
            self.dirty = True
            self.con.log('gui', '自走 啟用')
        elif not on and self.on:
            self.force_off('取消啟用')
        self._style()

    def _uncheck(self):
        self.btn.blockSignals(True)
        self.btn.setChecked(False)
        self.btn.blockSignals(False)
        self._style()

    def _style(self):
        self.btn.setText('自走啟用中 — 按一下停車' if self.on else '啟用自走（車子會動）')
        self.btn.setStyleSheet(BTN_ON if self.on else BTN_OFF)

    def force_off(self, why=''):
        """停用自走（緊急停止、程式停了、關視窗時也會呼叫）。"""
        was = self.on
        self.on = False
        for _ in range(3):
            self.con.ros.lead_enable(False)
        self._uncheck()
        if was:
            self.con.log('gui', f'自走 停用{"（" + why + "）" if why else ""}')

    # ================================================================ 定時更新
    def tick(self, n):
        """每 0.1 秒：送啟用訊號和設定。"""
        running = self.con.pm.is_running('lead')
        if self.on:
            if running:
                self.con.ros.lead_enable(True)
            else:
                self.force_off('自走程式停了')
        if running and (self.dirty or n % 20 == 0):
            self.con.ros.lead_config(self.live_config())
            self.dirty = False

    def update_status(self, st):
        """每 0.5 秒：顯示 /lead/status。"""
        gain = self.con.gain_value(quiet=True)
        self.lbl_gain.setText(f'ERPM 換算值 ＊：{gain if gain is not None else colored("沒填", BAD)}'
                              '（在「② 雙車通訊」改，兩邊共用）')
        self._show_pending()
        S = self.st
        if st is None:
            for lab in S.values():
                lab.setText('—')
            S['mode'].setText(colored('自走程式沒有在跑' if not self.con.pm.is_running('lead') else '啟動中…', GRAY))
            return
        mode = st.get('mode')
        txt = colored(st.get('mode_zh') or mode, MODE_COLOR.get(mode, GRAY), True)
        if st.get('reason'):
            txt += '　' + colored(st['reason'], BAD if mode == 'blocked' else WARN)
        if not st.get('enabled') and not self.on:
            txt += colored('　（按「啟用自走」才會動）', GRAY)
        S['mode'].setText(txt)
        S['cmd'].setText(f'速度 {st.get("cmd_speed", 0):.2f} m/s　轉向 {st.get("cmd_steer", 0):+.3f} rad　'
                         + (colored('Pure Pursuit 正常', OK) if st.get('drive_fresh')
                            else colored('Pure Pursuit 沒有輸出', WARN)))
        vm, vt = st.get('v_meas'), st.get('v_tf')
        meas = '—' if vm is None else f'VESC {vm:+.2f} m/s'
        if vt is not None:
            meas += f'　定位估計 {vt:+.2f} m/s'
        if vm is not None and vm < -0.05 and st.get('cmd_speed', 0) >= 0:
            meas += '　' + colored('車速是負的：對方會把這台當成靜止。換算值改成相反的正負號', BAD, True)
        S['meas'].setText(meas)
        s, d = st.get('s'), st.get('d')
        if s is None or d is None:
            S['track'].setText(colored('沒有定位或沒有中心線', GRAY) if st.get('pose_age') is None
                               else f'定位 {st["pose_age"]:.2f} 秒前')
        else:
            dc = OK if abs(d) <= 0.05 else (WARN if abs(d) <= 0.15 else BAD)
            S['track'].setText(f's = {s:.2f} / {st.get("track_len") or 0:.2f} m　離中心線 '
                               + colored(f'{d * 100:+.0f} cm', dc, True)
                               + f'（後車希望 5 cm 內）　車頭差 {st.get("heading_err_deg")}°')
        f = st.get('front')
        S['front'].setText('—（沒有雷達資料，或範圍內沒有東西）' if f is None else f'{f:.2f} m')
        if not st.get('peer_alive'):
            S['peer'].setText(colored('離線', WARN))
        else:
            ps, gap = st.get('peer_state'), st.get('gap')
            txt = colored(PEER_STATE_ZH.get(ps, str(ps)), BLUE if ps == 3 else OK, True)
            if gap is not None:
                txt += f'　在{"前" if gap >= 0 else "後"}方 {abs(gap):.2f} m'
            if st.get('map_match') is False:
                txt += '　' + colored('地圖不一致', BAD, True)
            S['peer'].setText(txt)
