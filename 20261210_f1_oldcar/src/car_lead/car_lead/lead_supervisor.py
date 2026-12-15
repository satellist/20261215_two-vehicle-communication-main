"""lead_supervisor：前車（被超車的那台）自走的安全仲裁 + 雙車協調。

指令流：
    car_control 的 pure_pursuit（沿中心線，沒有改它）
        -> /lead/drive（由 /ackermann_cmd remap 過來）
        -> [這個節點：啟用開關、安全檢查、速度策略、加減速限制]
        -> /drive -> lead_bridge（drive_to_vesc_bridge + 看門狗）-> VESC

只有「啟用」時才會輸出 /drive：
    - 啟用要靠 /lead/enable（std_msgs/Bool）持續送 True（GUI 每 0.1 秒送一次）。
      超過 enable_timeout 沒收到 = 自動停用。GUI 當掉、SSH 斷線時車子會停下，不會繼續自走。
    - 停用時不發 /drive（搖桿才能接手）；剛停用時先連發幾次停車。

啟用中，以下任一情況「立刻停車」（速度 0、轉向 0）：
    定位（TF map->base_link）失效或太舊、Pure Pursuit 沒有輸出、車頭方向跟中心線相反、
    偏離中心線太遠、正前方有障礙（雷達）、雷達沒有資料、偵測到車子在倒退（換算值正負號反了）

其餘由速度策略決定目標速度（policy.py），再經過加減速限制，轉向照 Pure Pursuit：
    巡航、對方超車中降速、對方離線時平順停車 / 降速

另外：
    /v2v/ego_state  把本車狀態送給對方（0 正常、2 讓路中、255 停止），對方 GUI 看得到
    /lead/status    JSON，給 GUI 顯示
    /lead/config    JSON，GUI 即時調整巡航速度 / 讓路設定（不用重開）
"""
import collections
import json
import math
import signal
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String, UInt8
import tf2_ros

from .policy import (PolicyConfig, Ramp, SpeedPolicy, V2V_NORMAL, V2V_STOP, V2V_YIELDING,
                     front_min_range, wrap_angle)

try:
    from car_v2v.track import Track
except ImportError:      # 沒有 car_v2v 時不算賽道進度 / 橫向偏移
    Track = None

try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:
    VescStateStamped = None

MODE_ZH = {'idle': '未啟用', 'cruise': '巡航', 'yield': '讓路（降速）', 'peer_slow': '對方離線，降速',
           'peer_stop': '對方離線，停車', 'blocked': '停車（安全）'}
# 可以用 /lead/config 即時改的節點參數（策略參數見 policy.PolicyConfig）
LIVE_NODE_KEYS = ('front_stop_dist', 'max_offtrack')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LeadSupervisor(Node):
    def __init__(self):
        super().__init__('lead_supervisor')
        p = self.declare_parameter
        p('rate_hz', 20.0)
        p('enable_timeout', 0.5)         # 秒，沒收到 /lead/enable 就停用
        p('drive_timeout', 0.25)         # 秒，Pure Pursuit 沒輸出就停車
        p('stop_burst', 10)              # 停用後連發幾次停車
        p('input_topic', '/lead/drive')
        p('output_topic', '/drive')
        p('map_frame', 'map')
        p('base_frame', 'base_link')
        p('pose_max_age', 0.3)           # 秒，定位太舊就停車（原本的 Pure Pursuit 不檢查這個）
        p('centerline_csv', '')          # 跟 Pure Pursuit、car_v2v 同一條；空 = 不檢查偏離 / 方向
        p('max_offtrack', 0.5)           # m，離中心線超過就停車；0 = 不檢查
        p('heading_max_deg', 100.0)      # 車頭跟中心線方向差超過就停車；0 = 不檢查
        p('scan_topic', '/scan')
        p('front_stop_dist', 0.30)       # m，正前方這個距離內有東西就停車；0 = 不用雷達防撞
        p('front_half_angle_deg', 12.0)  # 正前方的範圍：±這個角度
        p('front_angle_offset_deg', 0.0)   # 雷達裝歪的補償
        p('front_clear_s', 1.0)          # 障礙消失後等多久才再走
        p('reverse_guard', True)         # 指令往前但車子在倒退 -> 停車並鎖住（換算值正負號反了）
        p('core_topic', '/sensors/core')
        p('speed_to_erpm_gain', 4614.0)  # 只用來顯示實測車速
        d = PolicyConfig()
        for name in ('cruise_speed', 'max_speed', 'accel', 'decel', 'peer_lost_mode', 'peer_lost_speed',
                     'peer_recover_s', 'yield_enable', 'yield_on_request', 'yield_factor',
                     'yield_min_speed', 'yield_gap_behind', 'yield_gap_ahead', 'yield_hold_s'):
            p(name, getattr(d, name))

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.enable_timeout, self.drive_timeout = float(g('enable_timeout')), float(g('drive_timeout'))
        self.stop_burst = int(g('stop_burst'))
        self.map_frame, self.base_frame = g('map_frame'), g('base_frame')
        self.pose_max_age = float(g('pose_max_age'))
        self.max_offtrack = float(g('max_offtrack'))
        self.heading_max = math.radians(float(g('heading_max_deg')))
        self.front_stop_dist = float(g('front_stop_dist'))
        self.front_half = math.radians(float(g('front_half_angle_deg')))
        self.front_offset = math.radians(float(g('front_angle_offset_deg')))
        self.front_clear_s = float(g('front_clear_s'))
        self.reverse_guard = bool(g('reverse_guard'))
        self.erpm_gain = float(g('speed_to_erpm_gain')) or 4614.0
        cfg = PolicyConfig().updated({f: g(f) for f in PolicyConfig.__dataclass_fields__})
        self.policy = SpeedPolicy(cfg)
        self.ramp = Ramp()
        self.dt = 1.0 / float(g('rate_hz'))

        self.track = None
        csv_path = g('centerline_csv')
        if csv_path and Track is not None:
            try:
                self.track = Track.from_csv(csv_path)
                self.get_logger().info(f'中心線：{csv_path}（全長 {self.track.length:.2f} m）')
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'中心線載入失敗（{csv_path}）：{e}；不檢查偏離和車頭方向')
        elif not csv_path:
            self.get_logger().warn('沒有設定 centerline_csv：不檢查偏離和車頭方向')
        self.track_hint = None

        # 狀態
        self.enable_t = None
        self.enabled = False
        self.stops_left = 0
        self.drive = None            # (msg, monotonic)
        self.peer_alive = None       # (bool, monotonic)
        self.opp = None              # (dict, monotonic)
        self.front = None            # (最近距離, monotonic)
        self.front_block_until = 0.0
        self.core_v = None           # (實測車速, monotonic)
        self.hist = collections.deque(maxlen=max(4, int(0.5 / self.dt)))   # (t, x, y, yaw)
        self.fwd_since = None        # 從什麼時候開始連續送出往前的指令
        self.latched = ''            # 鎖住的停車原因（停用後才解除）
        self.mode, self.reason = 'idle', ''
        self.last_cmd = (0.0, 0.0)
        self.last_why = None
        self.s = self.d = self.heading_err = self.v_tf = None
        self.pose_age = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Bool, '/lead/enable', self.on_enable, 10)
        self.create_subscription(String, '/lead/config', self.on_config, 10)
        self.create_subscription(AckermannDriveStamped, g('input_topic'), self.on_drive, 10)
        self.create_subscription(Bool, '/v2v/peer_alive', self.on_peer_alive, 10)
        self.create_subscription(String, '/v2v/opponent', self.on_opponent, 10)
        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan, qos_profile_sensor_data)
        if VescStateStamped is not None:
            self.create_subscription(VescStateStamped, g('core_topic'), self.on_core, 10)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, g('output_topic'), 10)
        self.pub_status = self.create_publisher(String, '/lead/status', 10)
        self.pub_v2v = self.create_publisher(UInt8, '/v2v/ego_state', 10)
        self.create_timer(self.dt, self.tick)
        self.create_timer(0.2, self.publish_status)
        c = self.policy.cfg
        self.get_logger().info(
            f'lead_supervisor 啟動（預設停用，需要 /lead/enable 持續送 True）：巡航 {c.cruise_speed:.2f} m/s，'
            f'上限 {c.max_speed:.2f} m/s，對方離線時 {c.peer_lost_mode}')

    # ---------------- 收資料 ----------------
    def on_enable(self, msg):
        self.enable_t = time.monotonic() if msg.data else None

    def on_config(self, msg):
        try:
            d = json.loads(msg.data)
            if not isinstance(d, dict):
                raise ValueError('要是 JSON 物件')
            new = self.policy.cfg.updated(d)
            node_vals = {}
            for k in LIVE_NODE_KEYS:
                if k in d:
                    v = d[k]
                    if isinstance(v, bool) or not isinstance(v, (int, float)) or not 0.0 <= v <= 10.0:
                        raise ValueError(f'{k} 要是 0 ~ 10 的數字')
                    node_vals[k] = float(v)
        except ValueError as e:
            self.get_logger().warn(f'/lead/config 被拒絕：{e}', throttle_duration_sec=2.0)
            return
        if new != self.policy.cfg or any(getattr(self, k) != v for k, v in node_vals.items()):
            self.get_logger().info(f'設定更新：{msg.data}')
        self.policy.cfg = new
        for k, v in node_vals.items():
            setattr(self, k, v)

    def on_drive(self, msg):
        self.drive = (msg, time.monotonic())

    def on_peer_alive(self, msg):
        self.peer_alive = (bool(msg.data), time.monotonic())

    def on_opponent(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            self.opp = (d, time.monotonic())

    def on_scan(self, m):
        r = front_min_range(m.ranges, m.angle_min, m.angle_increment, self.front_half,
                            max(m.range_min, 0.02), self.front_offset)
        self.front = (r, time.monotonic())

    def on_core(self, msg):
        self.core_v = (msg.state.speed / self.erpm_gain, time.monotonic())

    # ---------------- 定位 / 賽道 ----------------
    def update_pose(self, now):
        """更新 s、d、車頭方向差、由定位算出的前進速度。回傳定位是否有效。"""
        self.pose_age = None
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            self.hist.clear()
            self.s = self.d = self.heading_err = self.v_tf = None
            return False
        stamp = Time.from_msg(tf.header.stamp)
        # 時間戳 0 = 固定 TF（測試用），視為有效
        age = 0.0 if stamp.nanoseconds == 0 else (self.get_clock().now() - stamp).nanoseconds * 1e-9
        self.pose_age = age
        if not -0.1 < age < self.pose_max_age:
            self.hist.clear()
            self.v_tf = None
            return False
        t = tf.transform
        x, y, yaw = t.translation.x, t.translation.y, yaw_of(t.rotation)
        if self.track is not None:
            self.s, self.d, self.track_hint = self.track.project(x, y, self.track_hint)
            seg = self.track.seg[self.track_hint]
            self.heading_err = wrap_angle(yaw - math.atan2(seg[1], seg[0]))
        self.hist.append((now, x, y, yaw))
        t0, x0, y0, _ = self.hist[0]
        if now - t0 >= 0.3:
            self.v_tf = ((x - x0) * math.cos(yaw) + (y - y0) * math.sin(yaw)) / (now - t0)
        else:
            self.v_tf = None
        return True

    def hard_block(self, now, pose_ok):
        """啟用中必須立刻停車的原因（空字串 = 沒有）。"""
        if self.latched:
            return self.latched
        if not pose_ok:
            return '定位失效（沒有 map→base_link，或太久沒更新）'
        if self.drive is None or now - self.drive[1] > self.drive_timeout:
            return 'Pure Pursuit 沒有輸出（中心線有載入嗎？車頭朝行進方向嗎？）'
        if self.heading_max > 0 and self.heading_err is not None and abs(self.heading_err) > self.heading_max:
            return f'車頭方向跟中心線差 {math.degrees(abs(self.heading_err)):.0f}°（中心線是順時針）'
        if self.max_offtrack > 0 and self.d is not None and abs(self.d) > self.max_offtrack:
            return f'偏離中心線 {abs(self.d):.2f} m'
        if self.front_stop_dist > 0:
            if self.front is None or now - self.front[1] > 0.5:
                return '雷達沒有資料'
            if self.front[0] < self.front_stop_dist:
                self.front_block_until = now + self.front_clear_s
            if now < self.front_block_until:
                return f'正前方 {self.front[0]:.2f} m 有障礙'
        return ''

    # ---------------- 控制 ----------------
    def _msg(self, speed=0.0, steer=0.0):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.base_frame
        m.drive.speed = float(speed)
        m.drive.steering_angle = float(steer)
        return m

    def peer_inputs(self, now):
        alive = bool(self.peer_alive and self.peer_alive[0] and now - self.peer_alive[1] < 0.5)
        o = self.opp[0] if self.opp and now - self.opp[1] < 0.5 else None
        if o is None:
            return alive, None, None, None
        return alive, o.get('map_match'), o.get('state'), o.get('gap')

    def tick(self):
        now = time.monotonic()
        enabled = self.enable_t is not None and now - self.enable_t < self.enable_timeout
        if enabled != self.enabled:
            self.enabled = enabled
            self.get_logger().info('自走 啟用' if enabled else '自走 停用（交還控制權）')
            self.ramp.reset()
            self.fwd_since = None
            self.last_why = None
            if not enabled:
                self.stops_left = self.stop_burst
                self.latched = ''
        pose_ok = self.update_pose(now)
        target, mode, reason = self.policy.update(now, *self.peer_inputs(now))

        if not enabled:
            if self.stops_left > 0:
                self.stops_left -= 1
                self.pub_drive.publish(self._msg())
            self.mode, self.reason, self.last_cmd = 'idle', '', (0.0, 0.0)
            return

        why = self.hard_block(now, pose_ok)
        if why:
            self.ramp.reset()
            self.fwd_since = None
            out = self._msg()
            mode, reason = 'blocked', why
        else:
            c = self.policy.cfg
            v = self.ramp.step(target, self.dt, c.accel, c.decel)
            src = self.drive[0].drive
            v = max(0.0, min(v, c.max_speed, src.speed))     # Pure Pursuit 的 speed 參數是另一道上限
            out = self._msg(v, src.steering_angle)
            # 倒退偵測：連續 1 秒送出往前的指令，但定位顯示車子在往後退
            if v > 0.2:
                self.fwd_since = self.fwd_since or now
                if (self.reverse_guard and now - self.fwd_since > 1.0
                        and self.v_tf is not None and self.v_tf < -0.15):
                    self.latched = ('車子在倒退！ERPM 換算值的正負號反了（改成相反的正負號後重新啟動）。'
                                    '取消「啟用」才能解除')
                    out = self._msg()
                    mode, reason = 'blocked', self.latched
            else:
                self.fwd_since = None
        if (mode, reason) != self.last_why:
            if reason:
                # rclpy 規定同一行的日誌呼叫不能換嚴重等級（會丟 ValueError），所以分成兩行寫
                text = f'{MODE_ZH.get(mode, mode)}：{reason}'
                if mode in ('blocked', 'peer_stop'):
                    self.get_logger().warn(text)
                else:
                    self.get_logger().info(text)
            elif self.last_why is not None:
                self.get_logger().info(MODE_ZH.get(mode, mode))
            self.last_why = (mode, reason)
        self.pub_drive.publish(out)
        self.mode, self.reason = mode, reason
        self.last_cmd = (out.drive.speed, out.drive.steering_angle)

    def ego_state(self):
        if not self.enabled:
            return V2V_NORMAL
        if self.mode == 'yield':
            return V2V_YIELDING
        if self.mode in ('blocked', 'peer_stop'):
            return V2V_STOP
        return V2V_NORMAL

    def publish_status(self):
        now = time.monotonic()
        self.pub_v2v.publish(UInt8(data=self.ego_state()))
        alive, map_match, peer_state, gap = self.peer_inputs(now)
        c = self.policy.cfg
        r = lambda v, n=2: None if v is None else round(v, n)  # noqa: E731
        d = {
            'enabled': self.enabled, 'mode': self.mode, 'mode_zh': MODE_ZH.get(self.mode, self.mode),
            'reason': self.reason,
            'cmd_speed': round(self.last_cmd[0], 2), 'cmd_steer': round(self.last_cmd[1], 3),
            'cruise_speed': c.cruise_speed, 'max_speed': c.max_speed,
            'v_meas': r(self.core_v[0]) if self.core_v and now - self.core_v[1] < 0.5 else None,
            'v_tf': r(self.v_tf), 's': r(self.s), 'd': r(self.d, 3),
            'track_len': r(self.track.length) if self.track is not None else None,
            'heading_err_deg': None if self.heading_err is None else round(math.degrees(self.heading_err)),
            'pose_age': r(self.pose_age),
            'front': None if not self.front or now - self.front[1] > 0.5 or math.isinf(self.front[0])
            else round(self.front[0], 2),
            'drive_fresh': bool(self.drive and now - self.drive[1] <= self.drive_timeout),
            'peer_alive': alive, 'map_match': map_match, 'peer_state': peer_state, 'gap': gap,
            'ego_state': self.ego_state(),
        }
        self.pub_status.publish(String(data=json.dumps(d, ensure_ascii=False)))


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    # 自己處理 Ctrl+C / kill，確保關閉前還能送出停車指令
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = LeadSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.enabled:   # 只有正在控制車子時才送停車，不干擾搖桿
            for _ in range(5):
                node.pub_drive.publish(node._msg())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
