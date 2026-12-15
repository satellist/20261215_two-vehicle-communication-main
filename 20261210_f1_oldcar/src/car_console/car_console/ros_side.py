"""GUI 的 ROS 端：訂閱感測器 / 雙車通訊 / 自走狀態、查 TF。

會發布的指令只有：
    「緊急停止」      /commands/motor/speed = 0
    「啟用自走」開關  /lead/enable（持續送 True；car_lead 的 lead_supervisor 收不到就停車）
    自走設定          /lead/config（巡航速度、讓路設定）
"""
import collections
import json
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float64, String
import tf2_ros

try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:
    VescStateStamped = None


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RosSide:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('car_console')
        self._lock = threading.Lock()
        self._scan = None
        self._t = {k: collections.deque(maxlen=400) for k in ('scan', 'imu')}
        self._vesc = (None, 0.0)
        self.json = {}            # topic -> (dict, 收到時間)
        self.events = collections.deque()   # ('recv' | 'status' | 'xfer', dict)
        n = self.node
        n.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        n.create_subscription(Imu, '/sensors/imu/raw', lambda _m: self._tick('imu'), qos_profile_sensor_data)
        if VescStateStamped is not None:
            n.create_subscription(VescStateStamped, '/sensors/core', self._on_vesc, 10)
        for topic, ev in (('/v2v/link', None), ('/v2v/opponent', None), ('/v2v/map_xfer', 'xfer'),
                          ('/v2v/text_recv', 'recv'), ('/v2v/text_status', 'status'),
                          ('/lead/status', None)):
            n.create_subscription(String, topic, lambda m, t=topic, e=ev: self._on_json(t, e, m), 10)
        self.pub_lead_enable = n.create_publisher(Bool, '/lead/enable', 10)
        self.pub_lead_config = n.create_publisher(String, '/lead/config', 10)
        self.pub_text = n.create_publisher(String, '/v2v/send_text', 10)
        self.pub_map = n.create_publisher(String, '/v2v/send_map', 10)
        self.pub_speed = n.create_publisher(Float64, '/commands/motor/speed', 10)
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, n)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(n)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        try:
            self.ex.spin()
        except Exception:  # noqa: BLE001  關閉時 spin 會丟例外
            pass

    def _tick(self, key):
        self._t[key].append(time.monotonic())

    def _on_scan(self, m):
        self._scan = m
        self._tick('scan')

    def _on_vesc(self, m):
        self._vesc = (m, time.monotonic())

    def _on_json(self, topic, ev, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self._lock:
            self.json[topic] = (d, time.monotonic())
            if ev:
                self.events.append((ev, d))

    # ---------------- 讀取 ----------------
    def hz(self, key):
        now = time.monotonic()
        ts = [t for t in list(self._t[key]) if now - t < 2.0]
        return (len(ts) - 1) / max(ts[-1] - ts[0], 1e-3) if len(ts) >= 2 else 0.0

    def vesc(self):
        """(電壓, ERPM) 或 None。"""
        m, t = self._vesc
        if m is None or time.monotonic() - t > 1.0:
            return None
        return m.state.voltage_input, m.state.speed

    def latest(self, topic, max_age=None):
        with self._lock:
            e = self.json.get(topic)
        if e is None or (max_age is not None and time.monotonic() - e[1] > max_age):
            return None
        return e[0]

    def pop_events(self):
        with self._lock:
            out = list(self.events)
            self.events.clear()
        return out

    def lookup(self, target, source):
        """(x, y, yaw, 年齡秒) 或 None。固定 TF 的年齡沒有意義。"""
        try:
            t = self.tf.lookup_transform(target, source, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        age = (self.node.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation), age

    def scan_in_map(self, step=3):
        s = self._scan
        if s is None:
            return None
        tf = self.lookup('map', s.header.frame_id or 'laser')
        if tf is None or tf[3] > 1.0:
            return None
        r = np.asarray(s.ranges, dtype=np.float32)[::step]
        a = s.angle_min + np.arange(len(s.ranges), dtype=np.float32)[::step] * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r < s.range_max)
        lx, ly = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        c, sn = math.cos(tf[2]), math.sin(tf[2])
        return np.stack([tf[0] + c * lx - sn * ly, tf[1] + sn * lx + c * ly], axis=1)

    # ---------------- 發布 ----------------
    def send_text(self, text):
        self.pub_text.publish(String(data=text))

    def send_map(self, path):
        self.pub_map.publish(String(data=path))

    def stop_motor(self):
        """緊急停止：送 ERPM = 0（不碰轉向）。"""
        try:
            self.pub_speed.publish(Float64(data=0.0))
        except Exception:  # noqa: BLE001  視窗關閉中
            pass

    def lead_enable(self, on):
        """自走的啟用訊號。True 要持續送（lead_supervisor 0.5 秒沒收到就停車）。"""
        try:
            self.pub_lead_enable.publish(Bool(data=bool(on)))
        except Exception:  # noqa: BLE001  視窗關閉中
            pass

    def lead_config(self, d):
        try:
            self.pub_lead_config.publish(String(data=json.dumps(d, ensure_ascii=False)))
        except Exception:  # noqa: BLE001
            pass

    def node_names(self):
        try:
            return set(self.node.get_node_names())
        except Exception:  # noqa: BLE001
            return set()

    def cmd_publishers(self):
        """除了 GUI 以外，誰在發 /commands/motor/speed。"""
        try:
            infos = self.node.get_publishers_info_by_topic('/commands/motor/speed')
        except Exception:  # noqa: BLE001
            return []
        return sorted({i.node_name for i in infos if i.node_name != self.node.get_name()})

    def shutdown(self):
        try:
            self.ex.shutdown(timeout_sec=1.0)
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
