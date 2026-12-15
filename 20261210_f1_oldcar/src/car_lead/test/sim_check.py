#!/usr/bin/env python3
"""不會動到車子的整合檢查：用假的定位、假的雷達、假的對方資料，跑一次 lead.launch.py 整條鏈。

    source install/setup.bash
    python3 src/car_lead/test/sim_check.py

在獨立的 ROS_DOMAIN_ID（預設 77）+ 只限本機 下執行，所以碰不到真的 VESC 驅動、
定位或另一台車：送出的馬達指令沒有人收。大約 40 秒，最後印出每一項 PASS / FAIL。
"""
import json
import math
import os
import signal
import subprocess
import sys
import time

os.environ['ROS_DOMAIN_ID'] = os.environ.get('SIM_DOMAIN_ID', '77')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy  # noqa: E402
from ackermann_msgs.msg import AckermannDriveStamped  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Bool, Float64, String, UInt8  # noqa: E402
import tf2_ros  # noqa: E402

CSV = '/tmp/lead_sim_centerline.csv'
LOG = '/tmp/lead_sim_launch.log'
GAIN, CRUISE, WHEELBASE = 4614.0, 0.4, 0.33


def make_track():
    """順時針的操場形賽道：直道 4 m、半徑 1.5 m，每 5 cm 一點。回傳起點 (x, y, yaw)。"""
    pts, R, L, ds = [], 1.5, 4.0, 0.05
    n = int(L / ds)
    pts += [(i * ds, R) for i in range(n)]                                   # 上直道，往 +x
    m = int(math.pi * R / ds)
    pts += [(L + R * math.sin(k * math.pi / m), R * math.cos(k * math.pi / m)) for k in range(m)]
    pts += [(L - i * ds, -R) for i in range(n)]                              # 下直道，往 -x
    pts += [(-R * math.sin(k * math.pi / m), -R * math.cos(k * math.pi / m)) for k in range(m)]
    with open(CSV, 'w') as f:
        f.write('x,y\n')
        f.writelines(f'{x:.4f},{y:.4f}\n' for x, y in pts)
    return 0.5, R + 0.08, 0.0        # 起點故意偏 8 cm，看 Pure Pursuit 會不會收回來


class Sim:
    def __init__(self):
        rclpy.init()
        self.n = n = rclpy.create_node('lead_sim_check')
        self.x, self.y, self.yaw = make_track()
        self.cmd = (0.0, 0.0)            # /drive 最後的 (速度, 轉向)
        self.cmd_t = None
        self.erpm = None
        self.erpm_log, self.speed_log, self.status_log, self.ego_log = [], [], [], []
        self.status = {}
        self.enable = False
        self.obstacle = False
        self.peer = None                 # None = 不送；dict = /v2v/opponent 的內容
        self.tfb = tf2_ros.TransformBroadcaster(n)
        self.pub_scan = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.pub_enable = n.create_publisher(Bool, '/lead/enable', 10)
        self.pub_config = n.create_publisher(String, '/lead/config', 10)
        self.pub_alive = n.create_publisher(Bool, '/v2v/peer_alive', 10)
        self.pub_opp = n.create_publisher(String, '/v2v/opponent', 10)
        self.pub_drive = n.create_publisher(AckermannDriveStamped, '/drive', 10)
        n.create_subscription(AckermannDriveStamped, '/drive', self.on_drive, 10)
        n.create_subscription(Float64, '/commands/motor/speed', self.on_erpm, 10)
        n.create_subscription(String, '/lead/status', self.on_status, 10)
        n.create_subscription(UInt8, '/v2v/ego_state', lambda m: self.ego_log.append((time.monotonic(), m.data)), 10)
        self.results = []

    def on_drive(self, m):
        self.cmd = (m.drive.speed, m.drive.steering_angle)
        self.cmd_t = time.monotonic()
        self.speed_log.append((self.cmd_t, m.drive.speed))

    def on_erpm(self, m):
        self.erpm = m.data
        self.erpm_log.append((time.monotonic(), m.data))

    def on_status(self, m):
        self.status = json.loads(m.data)
        self.status_log.append((time.monotonic(), self.status))

    def step(self, dt, k):
        # 車子模型：/drive 超過 0.3 秒沒更新就當成停住；Pure Pursuit 送出的是 -轉向角（跟實車的橋接一樣）
        v, steer = self.cmd if self.cmd_t and time.monotonic() - self.cmd_t < 0.3 else (0.0, 0.0)
        self.yaw += v * math.tan(-steer) / WHEELBASE * dt
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        now = self.n.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.tfb.sendTransform(t)
        if k % 5 == 0:
            s = LaserScan()
            s.header.stamp, s.header.frame_id = now, 'laser'
            s.angle_min, s.angle_increment = -2.356, 0.004363
            s.angle_max = s.angle_min + 1080 * s.angle_increment
            s.range_min, s.range_max = 0.02, 30.0
            r = [5.0] * 1081
            if self.obstacle:
                r[520:561] = [0.20] * 41
            s.ranges = r
            self.pub_scan.publish(s)
            if self.enable:
                self.pub_enable.publish(Bool(data=True))
            if self.peer is not None:
                self.pub_alive.publish(Bool(data=True))
                self.pub_opp.publish(String(data=json.dumps(self.peer)))

    def run(self, seconds):
        t_end, k, dt = time.monotonic() + seconds, 0, 0.02
        nxt = time.monotonic()
        while time.monotonic() < t_end:
            self.step(dt, k)
            k += 1
            nxt += dt
            rclpy.spin_once(self.n, timeout_sec=0.0)
            while time.monotonic() < nxt:
                rclpy.spin_once(self.n, timeout_sec=max(0.0, nxt - time.monotonic()))

    def config(self, **kw):
        self.pub_config.publish(String(data=json.dumps(kw)))

    def check(self, name, ok, detail=''):
        self.results.append(bool(ok))
        print(f'{"PASS" if ok else "FAIL"}  {name}  {detail}', flush=True)

    def speeds(self, t0, t1=None):
        t1 = t1 or time.monotonic()
        return [v for t, v in self.speed_log if t0 <= t <= t1]

    def mode(self):
        return self.status.get('mode')


def main():
    sim = Sim()
    C = sim.check
    sim.run(1.5)
    # 這支程式自己就各佔一個：超過 1 才是別人
    busy = sim.n.count_subscribers('/commands/motor/speed') > 1 or sim.n.count_publishers('/drive') > 1
    if busy:
        print('這個 ROS_DOMAIN_ID 裡已經有別的控制程式在跑，換一個 SIM_DOMAIN_ID 再試。')
        return 2
    log = open(LOG, 'w')
    proc = subprocess.Popen(
        ['ros2', 'launch', 'car_lead', 'lead.launch.py', f'centerline_csv:={CSV}', f'cruise_speed:={CRUISE}',
         'peer_lost_mode:=ignore', f'speed_to_erpm_gain:={GAIN}'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        t0 = time.monotonic()
        while not sim.status and time.monotonic() - t0 < 20:
            sim.run(0.5)
        C('三個節點啟動、/lead/status 有回報', bool(sim.status), f'{time.monotonic() - t0:.1f} s')
        sim.run(2.0)
        C('沒有啟用時不送行駛指令', all(v == 0 for v in sim.speeds(t0)) and sim.mode() == 'idle',
          f'mode={sim.mode()} 指令數={len(sim.speeds(t0))}')
        C('狀態有賽道位置', sim.status.get('s') is not None and abs(sim.status.get('d', 9) - 0.08) < 0.03,
          f's={sim.status.get("s")} d={sim.status.get("d")} 車頭差={sim.status.get("heading_err_deg")}°')

        # ---- 啟用：平順加速到巡航
        sim.enable, t1 = True, time.monotonic()
        sim.run(5.0)
        sp = sim.speeds(t1)
        reach = next((t - t1 for t, v in sim.speed_log if t >= t1 and v >= CRUISE - 0.01), None)
        C('啟用後加速到巡航速度、不超過', sp and abs(sp[-1] - CRUISE) < 0.01 and max(sp) <= CRUISE + 1e-6
          and sim.mode() == 'cruise', f'最後 {sp[-1] if sp else None} m/s，mode={sim.mode()}')
        C('加速有斜率（0.3 m/s²，約 1.3 秒）', reach is not None and 1.0 < reach < 2.2, f'{reach and round(reach, 2)} s')
        want = CRUISE * GAIN
        C('橋接換算出正確的 ERPM', sim.erpm is not None and abs(sim.erpm - want) < 0.02 * want,
          f'{sim.erpm}（預期 {want:.0f}）')
        sim.run(8.0)
        ds = [abs(s['d']) for t, s in sim.status_log if t > time.monotonic() - 4 and s.get('d') is not None]
        C('Pure Pursuit 沿中心線走（最後 4 秒）', ds and max(ds) < 0.10,
          f'離中心線最大 {max(ds) * 100 if ds else -1:.1f} cm，s={sim.status.get("s")}')

        # ---- 前方障礙：立刻停，淨空 1 秒後才走
        sim.obstacle, t2 = True, time.monotonic()
        sim.run(1.0)
        stop_t = next((t - t2 for t, v in sim.speed_log if t >= t2 and v == 0), None)
        C('前方有障礙立刻停車', stop_t is not None and stop_t < 0.35 and sim.mode() == 'blocked',
          f'{stop_t and round(stop_t, 2)} s，{sim.status.get("reason")}')
        C('停車時送給對方的狀態 = 255', sim.ego_log and sim.ego_log[-1][1] == 255, f'{sim.ego_log[-1][1] if sim.ego_log else None}')
        sim.obstacle, t3 = False, time.monotonic()
        sim.run(0.6)
        still = all(v == 0 for v in sim.speeds(t3))
        sim.run(3.0)
        C('淨空後等 1 秒才重新起步', still and abs(sim.cmd[0] - CRUISE) < 0.01, f'之後 {sim.cmd[0]:.2f} m/s')

        # ---- 邊跑邊改速度
        sim.config(cruise_speed=0.2)
        sim.run(1.5)
        C('/lead/config 改巡航速度', abs(sim.cmd[0] - 0.2) < 0.01, f'{sim.cmd[0]:.2f} m/s')
        sim.config(cruise_speed='fast')
        sim.config(cruise_speed=CRUISE, peer_lost_mode='stop')
        sim.peer = {'map_match': True, 'state': 0, 'gap': -3.0}
        sim.run(3.0)
        C('對方上線（巡航）時照常走', abs(sim.cmd[0] - CRUISE) < 0.01 and sim.mode() == 'cruise',
          f'{sim.cmd[0]:.2f} m/s mode={sim.mode()}')

        # ---- 對方超車中：降速
        sim.peer = {'map_match': True, 'state': 3, 'gap': -1.0}
        sim.run(1.5)
        C('對方超車中時降速到 0.7 倍', abs(sim.cmd[0] - 0.28) < 0.01 and sim.mode() == 'yield'
          and sim.ego_log[-1][1] == 2, f'{sim.cmd[0]:.2f} m/s mode={sim.mode()} 狀態碼={sim.ego_log[-1][1]}')

        # ---- 對方離線：平順停車
        sim.peer, t4 = None, time.monotonic()
        sim.run(2.5)
        sp = sim.speeds(t4 + 0.5)
        steps = [a - b for a, b in zip(sp, sp[1:]) if a > b]
        C('對方離線：平順減速到停（不是急煞）', sim.cmd[0] == 0 and sim.mode() == 'peer_stop'
          and steps and max(steps) <= 0.5 * 0.05 + 1e-6,
          f'mode={sim.mode()}，每步最多降 {round(max(steps), 3) if steps else None} m/s')
        sim.peer = {'map_match': False, 'state': 0, 'gap': -3.0}
        sim.run(2.0)
        C('地圖不一致時不走', sim.cmd[0] == 0 and '地圖' in (sim.status.get('reason') or ''), sim.status.get('reason'))
        sim.peer = {'map_match': True, 'state': 0, 'gap': -3.0}
        sim.run(3.0)
        C('通訊恢復後回到巡航', abs(sim.cmd[0] - CRUISE) < 0.01, f'{sim.cmd[0]:.2f} m/s')

        # ---- 定位中斷
        t5 = time.monotonic()
        real_send, sim.tfb.sendTransform = sim.tfb.sendTransform, lambda t: None
        sim.run(1.0)
        stop_t = next((t - t5 for t, v in sim.speed_log if t >= t5 and v == 0), None)
        C('定位中斷立刻停車', stop_t is not None and stop_t < 0.6 and sim.mode() == 'blocked',
          f'{stop_t and round(stop_t, 2)} s，{sim.status.get("reason")}')
        sim.tfb.sendTransform = real_send
        sim.run(2.5)

        # ---- 啟用訊號中斷（GUI 關掉 / 當掉）
        moving = sim.cmd[0] > 0.1
        sim.enable, t6 = False, time.monotonic()
        sim.run(1.5)
        stop_t = next((t - t6 for t, v in sim.speed_log if t >= t6 and v == 0), None)
        C('啟用訊號中斷 0.5 秒內停車', moving and stop_t is not None and stop_t < 0.75 and sim.mode() == 'idle'
          and sim.erpm == 0, f'{stop_t and round(stop_t, 2)} s，ERPM={sim.erpm}')

        # ---- 橋接看門狗：上游只送了幾筆指令就不見了
        sim.run(1.0)
        m = AckermannDriveStamped()
        m.drive.speed = 0.3
        for _ in range(5):
            sim.pub_drive.publish(m)
            sim.run(0.05)
        t7, peak = time.monotonic(), sim.erpm
        sim.run(1.0)
        zero_t = next((t - t7 for t, e in sim.erpm_log if t >= t7 and e == 0), None)
        C('橋接看門狗：/drive 中斷後自己送停車', peak and peak > 1000 and zero_t is not None and zero_t < 0.45,
          f'ERPM {peak:.0f} → 0，{zero_t and round(zero_t, 2)} s')
    finally:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
        log.close()
    # 原本的 Pure Pursuit 被 Ctrl+C 時會印 KeyboardInterrupt 的 Traceback，那是正常的；只看 car_lead 的兩個節點
    bad = [ln for ln in open(LOG, errors='replace')
           if ('[lead_supervisor' in ln or '[lead_bridge' in ln) and ('Traceback' in ln or 'Error' in ln)]
    C('car_lead 的兩個節點沒有例外、正常收尾', not bad, bad[-1].strip() if bad else f'記錄：{LOG}')
    print(f'\n{sum(sim.results)}/{len(sim.results)} 通過')
    sim.n.destroy_node()
    rclpy.shutdown()
    return 0 if all(sim.results) else 1


if __name__ == '__main__':
    sys.exit(main())
