"""v2v_bridge：雙車通訊 ROS 2 節點。兩台車跑完全一樣的程式。

自己 -> 對方（send_rate Hz）：
    位置 x,y,yaw（TF map->base_link）、速度 v（/odom）、賽道進度 s / 橫向偏移 d / 圈數（中心線），
    以及超車協商狀態碼（上層邏輯發布到 /v2v/ego_state）

對方 -> 自己，發布成 topic：
    /v2v/opponent         std_msgs/String  JSON，對方的完整狀態 + 資料年齡 + RSSI + 前後距離 gap
    /v2v/opponent_pose    geometry_msgs/PoseStamped（map 座標，已用速度補償延遲）
    /v2v/opponent_gap     std_msgs/Float32  對方在前面幾公尺（沿中心線，負值 = 對方在後面）
    /v2v/opponent_marker  visualization_msgs/Marker，在 RViz 顯示對手
    /v2v/peer_alive       std_msgs/Bool     peer_timeout 內有收到對方 = True
    /v2v/link             std_msgs/String  JSON，連線品質（每秒一次）
    /v2v/text_recv        std_msgs/String  JSON，收到對方的文字訊息 {from_id, msg_id, text, rssi}
    /v2v/text_status      std_msgs/String  JSON，自己送出的文字訊息狀態 {msg_id, text, status: sent|acked|failed, rtt_ms}

    /v2v/map_xfer         std_msgs/String  JSON，地圖包傳送 / 接收的進度 {role, state, name, pct, dest, error}

訂閱：
    /v2v/send_text        std_msgs/String  要送給對方的文字（UTF-8，最多約 78 個中文字 / 234 bytes）
    /v2v/send_map         std_msgs/String  要傳給對方的地圖 .pbstream 路徑（空字串 = map_file 參數；"cancel" = 取消）
                                           會連同名的 .pgm / .yaml / *_centerline*.csv 一起打包

車速來源：/odom（有開 vesc_to_odom 時）-> /sensors/core 的 ERPM / speed_to_erpm_gain。
地圖指紋：map_file（定位用的 .pbstream）算出 map_id 跟著每一包送出；兩台不同時 /v2v/opponent 的
    map_match = false，上層（超車）應該拒絕使用對方的位置。
"""

import collections
import json
import math
import os
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String, UInt8
from visualization_msgs.msg import Marker
import tf2_ros

from . import map_xfer
from . import protocol as P
from .serial_link import SerialLink
from .track import Track

try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:      # 沒有 vesc_msgs 時只能用 /odom
    VescStateStamped = None


def now_ms():
    return int(time.monotonic() * 1000) & 0xFFFFFFFF


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class V2VBridge(Node):
    def __init__(self):
        super().__init__('v2v_bridge')
        dp = self.declare_parameter
        dp('port', 'auto')               # auto = 自動找 /dev/serial/by-id/usb-Espressif*
        dp('channel', 1)                 # ESP-NOW 頻道 1~13，兩台車必須相同
        dp('group_id', 7)                # 隊伍代號 0~255，兩台車必須相同；別隊用不同值就互不干擾
        dp('tx_power_qdbm', 60)          # 發射功率，單位 0.25 dBm（60 = 15 dBm，最大 78）
        dp('car_id', 0)                  # 0 = 依 ESP32 MAC 自動產生；兩台車要不同
        dp('send_rate', 30.0)            # Hz
        dp('ping_rate', 2.0)             # Hz，量來回延遲
        dp('peer_timeout', 0.3)          # 秒，超過沒收到對方就視為斷線
        dp('map_frame', 'map')
        dp('base_frame', 'base_link')
        dp('odom_topic', '/odom')
        dp('centerline_csv', '')         # 空字串 = 不算 s/d
        dp('core_topic', '/sensors/core')   # 沒有 /odom 時用 VESC 的 ERPM 換算車速
        dp('speed_to_erpm_gain', 4532.8)    # 每台車自己的校正值；前進時算出來是負的就填負值
        dp('pose_max_age', 0.3)          # 秒，定位超過這麼久沒更新就不送位置
        dp('pose_jump_dist', 0.5)        # m，位置一次跳超過這麼多（重定位）就暫時不送位置；0 = 不檢查
        dp('pose_jump_hold', 1.0)        # 秒，跳動後多久不送位置（對方會當成沒有對手而停車）
        dp('map_file', '')             # 定位用的 .pbstream；空字串 = 不送地圖指紋
        dp('map_rx_dir', '~/maps/v2v_received')   # 收到的地圖包放這裡（每包一個新資料夾）
        dp('map_rx_enable', True)
        dp('map_chunk_rate', 35.0)       # 地圖分段每秒幾包。ESP32 MicroPython 版實測上限約 69 包/秒，
                                         # 位置 30 + 延遲量測 2 + 地圖 35 剛好不超過；送更快只會在 ESP32 排隊

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map_frame = gp('map_frame')
        self.base_frame = gp('base_frame')
        self.peer_timeout = float(gp('peer_timeout'))
        self.car_id_param = int(gp('car_id'))
        self.group = int(gp('group_id'))

        # 中心線
        self.track = None
        csv_path = gp('centerline_csv')
        self.cl_id = map_xfer.file_id16(csv_path) if csv_path else 0
        self.pose_max_age = float(gp('pose_max_age'))
        self.pose_jump_dist = float(gp('pose_jump_dist'))
        self.pose_jump_hold = float(gp('pose_jump_hold'))
        self.pose_prev = None        # (x, y, monotonic)：上一次查到的定位
        self.pose_hold_until = 0.0   # 這個時間之前不送位置（定位剛跳過）
        self.erpm_gain = float(gp('speed_to_erpm_gain')) or 4532.8
        self.map_file = gp('map_file')
        self.map_id = map_xfer.map_id_of(self.map_file) if self.map_file else 0
        if self.map_file and not self.map_id:
            self.get_logger().warn(f'找不到 map_file（{self.map_file}），不會送出地圖指紋')
        elif self.map_id:
            self.get_logger().info(f'地圖：{self.map_file}（指紋 {self.map_id:08x}）')
        self.map_chunk_rate = float(gp('map_chunk_rate'))
        self.map_tx = None           # map_xfer.Sender
        self.map_tx_info = {}
        self.map_preparing = False
        self.map_rx = map_xfer.Receiver(gp('map_rx_dir'), bool(gp('map_rx_enable')))
        self.map_xfer_seq = int(time.time()) & 0xFFFF
        self.map_last = {}           # role -> 最後一次發布的內容（變了才發）
        self.map_mismatch_warned = False
        if csv_path:
            try:
                self.track = Track.from_csv(csv_path)
                self.get_logger().info(
                    f'中心線：{csv_path}（{len(self.track.p0)} 點，全長 {self.track.length:.2f} m）')
            except Exception as e:
                self.get_logger().warn(f'中心線載入失敗（{csv_path}）：{e}；s/d 不會送出')
        else:
            self.get_logger().warn('沒有設定 centerline_csv；s/d/gap 不會送出')
        self.track_hint = None
        self.last_s = None
        self.lap = 0

        # 自己的狀態
        self.my_mac = None
        self.my_id = self.car_id_param if self.car_id_param > 0 else 0
        self.seq = 0
        self.ego_state = 0
        self.odom_v = 0.0
        self.odom_t = 0.0
        self.core_v = 0.0
        self.core_t = 0.0
        self.speed_src = None
        self.rx_gaps = []            # 這一秒內收到對方狀態的間隔（秒），看有沒有「一跳一跳」
        self.ego = None          # 最後一次送出的 State（算 gap 用）
        self.esp_info = None
        self.esp_stats = None

        # 對方的狀態
        self.peer = None             # 最後一次收到的 State
        self.peer_hdr = None
        self.peer_mac = None
        self.peer_rssi = None
        self.peer_rx_t = None        # time.monotonic()
        self.peer_last_seq = None
        self.rx_count = 0
        self.lost_count = 0
        self.rtt_ms = None
        self.ping_nonce = 0
        self.was_alive = False
        self.id_conflict_warned = False

        # 文字訊息
        self.text_seq = 0
        self.text_pending = {}       # msg_id -> dict(raw, text, tries, t_first, t_last)
        self.text_seen = collections.OrderedDict()   # (car_id, msg_id) -> None，去除重送造成的重複

        # ROS 介面
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, gp('odom_topic'), self.on_odom, 10)
        self.create_subscription(UInt8, '/v2v/ego_state', self.on_ego_state, 10)
        self.create_subscription(String, '/v2v/send_text', self.on_send_text, 10)
        if VescStateStamped is not None:
            self.create_subscription(VescStateStamped, gp('core_topic'), self.on_core, 10)
        self.create_subscription(String, '/v2v/send_map', self.on_send_map, 10)
        self.pub_map = self.create_publisher(String, '/v2v/map_xfer', 10)
        self.pub_text_recv = self.create_publisher(String, '/v2v/text_recv', 10)
        self.pub_text_status = self.create_publisher(String, '/v2v/text_status', 10)
        self.pub_opp = self.create_publisher(String, '/v2v/opponent', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/v2v/opponent_pose', 10)
        self.pub_gap = self.create_publisher(Float32, '/v2v/opponent_gap', 10)
        self.pub_marker = self.create_publisher(Marker, '/v2v/opponent_marker', 10)
        self.pub_alive = self.create_publisher(Bool, '/v2v/peer_alive', 10)
        self.pub_link = self.create_publisher(String, '/v2v/link', 10)

        self.link = SerialLink(port=gp('port'), channel=int(gp('channel')), group=self.group,
                               tx_power_qdbm=int(gp('tx_power_qdbm')),
                               on_frame=self.on_frame, on_state=self.on_serial_state,
                               log=lambda m: self.get_logger().warn(m)).start()

        self.create_timer(1.0 / float(gp('send_rate')), self.send_state)
        self.create_timer(1.0 / float(gp('ping_rate')), self.send_ping)
        self.create_timer(0.1, self.check_alive)
        self.create_timer(0.1, self.retry_text)
        self.create_timer(1.0, self.publish_link)
        self.create_timer(0.01, self.map_tick)
        self.stat_t0 = time.monotonic()
        self.stat_rx0 = 0
        self.stat_lost0 = 0
        self.rx_hz = 0.0
        self.loss_pct = 0.0

    # ---------------- 自己 ----------------
    def on_odom(self, msg):
        self.odom_v = msg.twist.twist.linear.x
        self.odom_t = time.monotonic()

    def on_core(self, msg):
        self.core_v = msg.state.speed / self.erpm_gain
        self.core_t = time.monotonic()

    def ego_speed(self):
        """回傳 (車速, 來源) 或 (None, None)。"""
        t = time.monotonic()
        if t - self.odom_t < 0.5:
            v, src = self.odom_v, '/odom'
        elif t - self.core_t < 0.5:
            v, src = self.core_v, '/sensors/core（ERPM）'
        else:
            v, src = None, None
        if src != self.speed_src:
            self.get_logger().info(f'車速來源：{src}' if src else '車速來源中斷（送出的車速會標成無效）')
            self.speed_src = src
        return v, src

    def on_ego_state(self, msg):
        if msg.data != self.ego_state:
            self.get_logger().info(
                f'ego_state -> {P.STATE_NAMES.get(msg.data, msg.data)}')
        self.ego_state = msg.data

    def pose_jumped(self, x, y):
        """定位是不是剛跳過（重定位套用的瞬間位置會跳）。跳過之後 pose_jump_hold 秒內回傳 True，
        這段時間不送位置：後車是用我們的位置和車速往前預測的，跳動的位置比沒有位置更危險。"""
        now = time.monotonic()
        prev, self.pose_prev = self.pose_prev, (x, y, now)
        if self.pose_jump_dist > 0 and prev is not None and now - prev[2] < 1.0:
            # 正常行駛一個週期（約 33 ms）走不到幾公分；另外留 5 m/s 的餘裕
            if math.hypot(x - prev[0], y - prev[1]) > self.pose_jump_dist + 5.0 * (now - prev[2]):
                self.pose_hold_until = now + self.pose_jump_hold
                self.get_logger().warn(
                    f'定位跳了 {math.hypot(x - prev[0], y - prev[1]):.2f} m（重定位？），'
                    f'{self.pose_jump_hold:.1f} 秒內不送位置')
        return now < self.pose_hold_until

    def build_state(self):
        st = P.State(state=self.ego_state, map_id=self.map_id, cl_id=self.cl_id)
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            stamp = Time.from_msg(tf.header.stamp)
            # 時間戳 0 = 固定 TF（測試用），視為有效；動態 TF 太久沒更新視為定位失效。
            # 位置有多舊一起送出去，對方才能正確往前推算。
            age = 0.0 if stamp.nanoseconds == 0 else \
                (self.get_clock().now() - stamp).nanoseconds * 1e-9
            if -0.05 < age < self.pose_max_age:
                t = tf.transform
                if not self.pose_jumped(t.translation.x, t.translation.y):
                    st.pose_age_ms = int(max(0.0, age) * 1000)
                    st.x, st.y = t.translation.x, t.translation.y
                    st.yaw = yaw_from_quat(t.rotation)
                    st.flags |= P.FLAG_POSE_VALID
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            pass
        v, _ = self.ego_speed()
        if v is not None:
            st.v = v
            st.flags |= P.FLAG_SPEED_VALID
        if self.track is not None and st.flags & P.FLAG_POSE_VALID:
            s, d, self.track_hint = self.track.project(st.x, st.y, self.track_hint)
            L = self.track.length
            if self.last_s is not None:
                if self.last_s > 0.75 * L and s < 0.25 * L:
                    self.lap += 1
                elif self.last_s < 0.25 * L and s > 0.75 * L:
                    self.lap -= 1
            self.last_s = s
            st.s, st.d, st.lap = s, d, max(0, self.lap)
            st.flags |= P.FLAG_TRACK_VALID
        return st

    def send_state(self):
        if not self.link.connected or self.my_id == 0:
            return
        st = self.build_state()
        self.ego = st
        self.seq = (self.seq + 1) & 0xFFFF
        h = P.Header(self.group, P.MSG_STATE, self.my_id, self.seq, now_ms())
        self.link.send_radio(P.encode_radio(h, st))

    def send_ping(self):
        if not self.link.connected or self.my_id == 0:
            return
        self.ping_nonce = (self.ping_nonce + 1) & 0xFFFFFFFF
        h = P.Header(self.group, P.MSG_PING, self.my_id, 0, now_ms())
        self.link.send_radio(P.encode_radio(h, P.Ping(self.ping_nonce)))

    # ---------------- 文字訊息 ----------------
    TEXT_RETRY_S = 0.3
    TEXT_MAX_TRIES = 3

    def _text_status(self, mid, text, status, rtt_ms=None):
        self.pub_text_status.publish(String(data=json.dumps(
            {'msg_id': mid, 'text': text, 'status': status, 'rtt_ms': rtt_ms}, ensure_ascii=False)))

    def on_send_text(self, msg):
        text = P.clip_utf8(msg.data)
        if not text:
            return
        self.text_seq = (self.text_seq % 0xFFFF) + 1
        mid = self.text_seq
        if not self.link.connected or self.my_id == 0:
            self._text_status(mid, text, 'failed')
            self.get_logger().warn('文字訊息沒送出：ESP32 還沒連上')
            return
        h = P.Header(self.group, P.MSG_TEXT, self.my_id, mid, now_ms())
        raw = P.encode_radio(h, P.Text(mid, text))
        t = time.monotonic()
        self.text_pending[mid] = {'raw': raw, 'text': text, 'tries': 1, 't_first': t, 't_last': t}
        self.link.send_radio(raw)
        self._text_status(mid, text, 'sent')

    def retry_text(self):
        t = time.monotonic()
        for mid, p in list(self.text_pending.items()):
            if t - p['t_last'] < self.TEXT_RETRY_S:
                continue
            if p['tries'] >= self.TEXT_MAX_TRIES:
                # 回條在序列埠執行緒處理，可能剛好同時 pop 掉，所以用 pop(…, None)
                if self.text_pending.pop(mid, None) is None:
                    continue
                self._text_status(mid, p['text'], 'failed')
                self.get_logger().warn(f'文字訊息 #{mid} 對方沒有回應（重送 {p["tries"]} 次）')
                continue
            p['tries'] += 1
            p['t_last'] = t
            self.link.send_radio(p['raw'])

    def on_text(self, h, body, rssi):
        # 不管是不是重複都要回條（可能是我們的回條掉了，對方才重送）
        ah = P.Header(self.group, P.MSG_TEXT_ACK, self.my_id, 0, now_ms())
        self.link.send_radio(P.encode_radio(ah, P.TextAck(body.msg_id)))
        key = (h.car_id, body.msg_id)
        if key in self.text_seen:
            return
        self.text_seen[key] = None
        while len(self.text_seen) > 200:
            self.text_seen.popitem(last=False)
        self.get_logger().info(f'收到 car {h.car_id} 的訊息 #{body.msg_id}：{body.text}')
        self.pub_text_recv.publish(String(data=json.dumps(
            {'from_id': h.car_id, 'msg_id': body.msg_id, 'text': body.text, 'rssi': rssi},
            ensure_ascii=False)))

    def on_text_ack(self, body):
        p = self.text_pending.pop(body.msg_id, None)
        if p is not None:
            rtt = round((time.monotonic() - p['t_first']) * 1000, 1)
            self._text_status(body.msg_id, p['text'], 'acked', rtt)

    # ---------------- 地圖包 ----------------
    def _map_pub(self, role, x, extra=None):
        d = {'role': role, 'state': x.state, 'error': x.error, 'pct': round(100 * x.progress(), 1)}
        d.update(extra or {})
        key = json.dumps(d, ensure_ascii=False, sort_keys=True)
        if self.map_last.get(role) != key:
            self.map_last[role] = key
            self.pub_map.publish(String(data=key))

    def _map_fail(self, why):
        self.map_last.pop('tx', None)
        self.get_logger().warn(f'地圖包沒送出：{why}')
        self.pub_map.publish(String(data=json.dumps(
            {'role': 'tx', 'state': 'failed', 'error': why, 'pct': 0.0}, ensure_ascii=False)))
        self.map_last.pop('tx', None)

    def on_send_map(self, msg):
        path = msg.data.strip()
        if path == 'cancel':
            if self.map_tx is not None and self.map_tx.active:
                self.map_tx.fail('已取消')
            return
        path = path or self.map_file
        if not path:
            return self._map_fail('沒有指定地圖（.pbstream）')
        if self.map_tx is not None and self.map_tx.active:
            return self._map_fail('上一份地圖還在傳')
        if not self.link.connected or self.my_id == 0:
            return self._map_fail('ESP32 還沒連上')
        if not self.peer_alive():
            return self._map_fail('對方不在線')
        v, _ = self.ego_speed()
        if v is not None and abs(v) > 0.1:
            return self._map_fail('車子在動，停車後再傳')
        if self.map_preparing:
            return self._map_fail('上一份地圖還在打包')
        self.map_preparing = True
        self.pub_map.publish(String(data=json.dumps(
            {'role': 'tx', 'state': 'packing', 'error': '', 'pct': 0.0}, ensure_ascii=False)))
        # 壓縮要 1 秒左右，放到背景做，位置封包才不會中斷
        threading.Thread(target=self._prepare_map, args=(path,), daemon=True).start()

    def _prepare_map(self, path):
        try:
            files = map_xfer.collect_map_files(path)
            data = map_xfer.pack(files)
            self.map_xfer_seq = (self.map_xfer_seq % 0xFFFF) + 1
            name = os.path.basename(files[0])[:-len('.pbstream')]
            tx = map_xfer.Sender(data, name, self.map_xfer_seq, self.map_chunk_rate,
                                 now=time.monotonic())
        except Exception as e:      # 背景執行緒：任何錯誤都要回報，不能悄悄卡住
            return self._map_fail(str(e) or repr(e))
        finally:
            self.map_preparing = False
        self.map_tx_info = {'name': tx.name, 'bytes': len(data),
                            'files': [os.path.basename(f) for f in files],
                            'map_id': f'{map_xfer.map_id_of(files[0]):08x}'}
        self.map_tx = tx
        self.get_logger().info(
            f'開始傳地圖包 {name}：{len(files)} 個檔，壓縮後 {len(data)} bytes，{tx.n} 段，'
            f'約 {tx.n / self.map_chunk_rate:.0f} 秒')

    def map_tick(self):
        now = time.monotonic()
        tx = self.map_tx
        if tx is not None:
            if tx.active:
                v, _ = self.ego_speed()
                if v is not None and abs(v) > 0.3:
                    tx.fail('車子開始移動，停止傳送')
                elif not self.link.connected:
                    tx.fail('ESP32 斷線')
                else:
                    for body in tx.poll(now):
                        mt = P.MSG_FILE_OFFER if isinstance(body, P.FileOffer) else P.MSG_FILE_CHUNK
                        self.link.send_radio(P.encode_radio(
                            P.Header(self.group, mt, self.my_id, 0, now_ms()), body))
            self._map_pub('tx', tx, dict(self.map_tx_info, seconds=round(now - tx.t_start, 1)))
            if not tx.active:
                if tx.state == 'done':
                    self.get_logger().info(f'地圖包 {tx.name} 傳送完成（{now - tx.t_start:.0f} 秒，'
                                           f'補送 {tx.sent - tx.n} 段）')
                else:
                    self.get_logger().warn(f'地圖包 {tx.name} 傳送失敗：{tx.error}')
                self.map_tx = None
        rx = self.map_rx
        if rx.offer is not None:
            self._send_file_status(rx.poll(now))
            self._map_pub('rx', rx, {'name': rx.offer.name, 'bytes': rx.offer.size, 'dest': rx.dest,
                                     'files': rx.files})

    def _send_file_status(self, st):
        if st is not None and self.link.connected and self.my_id:
            self.link.send_radio(P.encode_radio(
                P.Header(self.group, P.MSG_FILE_STATUS, self.my_id, 0, now_ms()), st))

    def on_file(self, h, body):
        now = time.monotonic()
        if h.msg_type == P.MSG_FILE_STATUS:
            if self.map_tx is not None:
                self.map_tx.on_status(body, now)
            return
        rx = self.map_rx
        before = rx.state
        if h.msg_type == P.MSG_FILE_OFFER:
            self._send_file_status(rx.on_offer(body, now))
            if before != 'receiving' and rx.state == 'receiving':
                self.get_logger().info(f'對方開始傳地圖包 {body.name}（{body.size} bytes，{body.n_chunks} 段）')
        else:
            self._send_file_status(rx.on_chunk(body, now))
        if before == 'receiving' and rx.state == 'done':
            self.get_logger().info(f'地圖包收完，已存到 {rx.dest}：{", ".join(rx.files)}')
        elif before == 'receiving' and rx.state == 'failed':
            self.get_logger().warn(f'地圖包接收失敗：{rx.error}')

    # ---------------- USB / ESP32 ----------------
    def on_serial_state(self, connected, port):
        if connected:
            self.get_logger().info(f'已連上 ESP32：{port}')
        else:
            self.get_logger().error(f'ESP32 斷線：{port}')
            self.esp_info = None

    def on_frame(self, ftype, payload):
        if ftype == P.USB_RX:
            self.on_radio(payload[:6], int.from_bytes(payload[6:7], 'little', signed=True),
                          payload[7:])
        elif ftype == P.USB_INFO:
            info = P.EspInfo.unpack(payload)
            first = self.esp_info is None
            self.esp_info = info
            self.my_mac = info.mac
            if self.car_id_param <= 0:
                self.my_id = (P.crc16_ccitt(info.mac) % 254) + 1
            if first:
                self.get_logger().info(
                    f'ESP32 MAC {P.mac_str(info.mac)}，韌體 v{info.fw_ver}，頻道 {info.channel}，'
                    f'group {info.group}，本車 car_id={self.my_id}')
                if info.channel != self.link.channel or info.group != self.group:
                    self.get_logger().warn('ESP32 設定和參數不一致，重送設定')
                    self.link.configure()
        elif ftype == P.USB_STATS:
            self.esp_stats = P.EspStats.unpack(payload)
        elif ftype == P.USB_LOG:
            self.get_logger().info(f'[ESP32] {payload.decode(errors="replace")}')

    def on_radio(self, src_mac, rssi, raw):
        pkt = P.decode_radio(raw)
        if pkt is None or pkt.header.group != self.group:
            return
        h = pkt.header
        if h.car_id == self.my_id:
            if not self.id_conflict_warned:
                self.get_logger().error(
                    f'收到相同 car_id={h.car_id} 的封包！請在其中一台車手動設定 car_id 參數')
                self.id_conflict_warned = True
            return
        if h.msg_type == P.MSG_PING:
            rh = P.Header(self.group, P.MSG_PONG, self.my_id, 0, now_ms())
            self.link.send_radio(P.encode_radio(rh, P.Pong(pkt.body.nonce, h.t_ms)))
            return
        if h.msg_type == P.MSG_PONG:
            rtt = (now_ms() - pkt.body.echo_t_ms) & 0xFFFFFFFF
            if rtt < 5000:
                self.rtt_ms = rtt if self.rtt_ms is None else 0.8 * self.rtt_ms + 0.2 * rtt
            return
        if h.msg_type == P.MSG_TEXT:
            self.on_text(h, pkt.body, rssi)
            return
        if h.msg_type == P.MSG_TEXT_ACK:
            self.on_text_ack(pkt.body)
            return
        if h.msg_type in (P.MSG_FILE_OFFER, P.MSG_FILE_CHUNK, P.MSG_FILE_STATUS):
            if pkt.body is not None:
                self.on_file(h, pkt.body)
            return
        if h.msg_type != P.MSG_STATE or pkt.body is None:
            return

        t = time.monotonic()
        if self.peer_last_seq is not None and self.peer_hdr is not None \
                and self.peer_hdr.car_id == h.car_id:
            gap = P.seq_gap(self.peer_last_seq, h.seq)
            if 0 < gap < 1000:
                self.lost_count += gap
            elif gap > 30000:      # 序號倒退（對方重開機）或重複封包
                pass
        self.peer_last_seq = h.seq
        if self.peer_rx_t is not None and t - self.peer_rx_t < 1.0:
            self.rx_gaps.append(t - self.peer_rx_t)
        self.peer, self.peer_hdr, self.peer_mac, self.peer_rssi = pkt.body, h, src_mac, rssi
        self.peer_rx_t = t
        self.rx_count += 1
        self.publish_opponent()

    # ---------------- 發布 ----------------
    def peer_alive(self):
        return self.peer_rx_t is not None and time.monotonic() - self.peer_rx_t < self.peer_timeout

    def publish_opponent(self):
        o = self.peer
        # 資料年齡 = 收到後經過多久 + 單程延遲（用量到的 RTT/2 估計），不需要兩台車對時
        one_way = (self.rtt_ms / 2000.0) if self.rtt_ms is not None else 0.010
        age = time.monotonic() - self.peer_rx_t + one_way + o.pose_age_ms / 1000.0
        gap = None
        # 兩台都知道自己的地圖才比；有一邊不知道（舊版或沒設定 map_file）= None
        map_match = (o.map_id == self.map_id) if (o.map_id and self.map_id) else None
        cl_match = (o.cl_id == self.cl_id) if (o.cl_id and self.cl_id) else None
        if map_match is False and not self.map_mismatch_warned:
            self.get_logger().error(
                f'對方的地圖（{o.map_id:08x}）跟本車（{self.map_id:08x}）不一樣！兩台的位置不能互相比較')
        self.map_mismatch_warned = map_match is False
        gap_ok = cl_match is not False      # 中心線不同時 s 不能互相比
        if (gap_ok and map_match is not False and self.track is not None and self.ego is not None
                and o.flags & P.FLAG_TRACK_VALID and self.ego.flags & P.FLAG_TRACK_VALID):
            # 取賽道上較近的方向（±半圈內），不看圈數；套圈判斷請另外比 lap
            gap = self.track.gap(self.ego.s, o.s)
            self.pub_gap.publish(Float32(data=float(gap)))

        d = {
            'car_id': self.peer_hdr.car_id, 'mac': P.mac_str(self.peer_mac),
            'seq': self.peer_hdr.seq, 'age_ms': round(age * 1000, 1), 'rssi': self.peer_rssi,
            'x': round(o.x, 3), 'y': round(o.y, 3), 'yaw': round(o.yaw, 4), 'v': round(o.v, 3),
            's': round(o.s, 3), 'd': round(o.d, 3), 'lap': o.lap,
            'state': o.state, 'state_name': P.STATE_NAMES.get(o.state, str(o.state)),
            'pose_valid': bool(o.flags & P.FLAG_POSE_VALID),
            'track_valid': bool(o.flags & P.FLAG_TRACK_VALID),
            'speed_valid': bool(o.flags & P.FLAG_SPEED_VALID),
            'gap': None if gap is None else round(gap, 3),
            'pose_age_ms': o.pose_age_ms, 'new_proto': o.has_ext,
            'map_id': f'{o.map_id:08x}' if o.map_id else None, 'map_match': map_match,
            'cl_match': cl_match,
        }
        self.pub_opp.publish(String(data=json.dumps(d)))

        if o.flags & P.FLAG_POSE_VALID:
            # 用速度往前推，補償資料年齡
            x = o.x + o.v * age * math.cos(o.yaw)
            y = o.y + o.v * age * math.sin(o.yaw)
            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.header.frame_id = self.map_frame
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.z = math.sin(o.yaw / 2)
            ps.pose.orientation.w = math.cos(o.yaw / 2)
            self.pub_pose.publish(ps)

            m = Marker()
            m.header = ps.header
            m.ns, m.id, m.type, m.action = 'v2v_opponent', 0, Marker.CUBE, Marker.ADD
            m.pose = ps.pose
            m.pose.position.z = 0.08
            m.scale.x, m.scale.y, m.scale.z = 0.50, 0.28, 0.16
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.2, 0.8
            m.lifetime.nanosec = int(self.peer_timeout * 1e9)
            self.pub_marker.publish(m)

    def check_alive(self):
        alive = self.peer_alive()
        self.pub_alive.publish(Bool(data=alive))
        if alive != self.was_alive:
            if alive:
                self.get_logger().info(
                    f'對方上線：car_id={self.peer_hdr.car_id} MAC {P.mac_str(self.peer_mac)}')
            else:
                self.get_logger().warn('對方斷線（超過 peer_timeout 沒收到資料）')
            self.was_alive = alive

    def publish_link(self):
        t = time.monotonic()
        dt = t - self.stat_t0
        rx = self.rx_count - self.stat_rx0
        lost = self.lost_count - self.stat_lost0
        self.rx_hz = rx / dt if dt > 0 else 0.0
        self.loss_pct = 100.0 * lost / (rx + lost) if (rx + lost) > 0 else 0.0
        self.stat_t0, self.stat_rx0, self.stat_lost0 = t, self.rx_count, self.lost_count
        s = self.esp_stats
        gaps, self.rx_gaps = self.rx_gaps, []
        d = {
            'map_id': f'{self.map_id:08x}' if self.map_id else None, 'map_file': self.map_file,
            'speed_src': self.speed_src,
            # 這一秒內兩包之間最久隔多久（正常約 33 ms；常常超過 100 ms 畫面就會一跳一跳）
            'rx_gap_max_ms': round(max(gaps) * 1000, 1) if gaps else None,
            'usb_connected': self.link.connected, 'port': self.link.port,
            'my_mac': P.mac_str(self.my_mac) if self.my_mac else None, 'my_id': self.my_id,
            'channel': self.link.channel, 'group': self.group,
            'peer_alive': self.peer_alive(),
            'peer_id': self.peer_hdr.car_id if self.peer_hdr else None,
            'peer_mac': P.mac_str(self.peer_mac) if self.peer_mac else None,
            'rssi': self.peer_rssi, 'rx_hz': round(self.rx_hz, 1),
            'loss_pct': round(self.loss_pct, 1),
            'rtt_ms': None if self.rtt_ms is None else round(self.rtt_ms, 1),
            'esp_tx_ok': s.tx_ok if s else None, 'esp_tx_fail': s.tx_fail if s else None,
            'esp_rx_drop': s.rx_drop if s else None,
            'usb_crc_errors': self.link.parser.crc_errors,
            'ego_state': P.STATE_NAMES.get(self.ego_state, self.ego_state),
            'pose_hold': t < self.pose_hold_until,     # 定位剛跳過，暫時不送位置
            'ego_s': round(self.ego.s, 3) if self.ego and self.ego.flags & P.FLAG_TRACK_VALID else None,
            'ego_d': round(self.ego.d, 3) if self.ego and self.ego.flags & P.FLAG_TRACK_VALID else None,
            'ego_v': round(self.ego.v, 3) if self.ego and self.ego.flags & P.FLAG_SPEED_VALID else None,
            'ego_pose_valid': bool(self.ego and self.ego.flags & P.FLAG_POSE_VALID),
        }
        self.pub_link.publish(String(data=json.dumps(d)))

    def destroy_node(self):
        self.link.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = V2VBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
