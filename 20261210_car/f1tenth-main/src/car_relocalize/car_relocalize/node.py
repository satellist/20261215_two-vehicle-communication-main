"""不需要 GUI 的全域重定位：車子放在地圖上任何位置，執行一次就開始定位。

    ros2 run car_relocalize relocalize                       # 用最新收到的地圖包（~/maps/v2v_received）
    ros2 run car_relocalize relocalize --map /path/to/map.yaml
    ros2 run car_relocalize relocalize --dry-run              # 只找位置，不送給 Cartographer
    ros2 run car_relocalize relocalize --pick 2               # 有歧義時，選第 2 個候選

前提：雷達（/scan）、TF base_link→laser、Cartographer（已經載入同一份地圖的 .pbstream）都在跑。
流程：拿一幀雷達跟地圖（.yaml/.pgm）比對 → 結束舊的定位軌跡（如果有）→ /start_trajectory 給初始位置
      → 等幾秒，檢查 Cartographer 定出來的位置跟雷達是否對得上。
結束碼：0 = 已定位；2 = 找到的位置有歧義或分數太低，沒有套用；1 = 其他錯誤。
"""
import argparse
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros

from . import poses
from .core import GridMap, Relocalizer, assess, scan_to_points

TRAJ_ACTIVE, TRAJ_FROZEN = 0, 2


class Reloc:
    def __init__(self, a):
        self.a = a
        self.node = rclpy.create_node('car_relocalize')
        self.scan = None
        self.node.create_subscription(LaserScan, a.scan_topic, self._on_scan, qos_profile_sensor_data)
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self.node)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        try:
            self.ex.spin()
        except Exception:  # noqa: BLE001  程式結束時 rclpy 關閉，spin 會丟例外，不用理
            pass

    def _on_scan(self, m):
        self.scan = m

    # ---------------- 小工具 ----------------
    def lookup(self, target, source, max_age=None):
        """回傳 (x, y, yaw) 或 None。"""
        try:
            t = self.tf.lookup_transform(target, source, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        if max_age is not None:
            stamp = Time.from_msg(t.header.stamp)
            if stamp.nanoseconds and (self.node.get_clock().now() - stamp).nanoseconds * 1e-9 > max_age:
                return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, poses.yaw_of(tr.rotation)

    def call(self, srv_type, name, req, timeout=20.0):
        cli = self.node.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=self.a.wait):
            raise RuntimeError(f'服務 {name} 不存在（Cartographer 有在跑嗎？）')
        done = threading.Event()
        fut = cli.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            raise RuntimeError(f'服務 {name} 逾時')
        return fut.result()

    def scan_points(self, wait):
        """等一幀雷達和 base→laser 的 TF，回傳 base_link 座標的點。"""
        t0 = time.monotonic()
        laser = None
        while time.monotonic() - t0 < wait:
            if self.scan is not None:
                laser = self.lookup(self.a.base_frame, self.scan.header.frame_id or 'laser')
                if laser is not None:
                    break
            time.sleep(0.1)
        if self.scan is None:
            raise RuntimeError(f'沒有收到 {self.a.scan_topic}（雷達有開嗎？）')
        if laser is None:
            raise RuntimeError(f'找不到 TF {self.a.base_frame}→{self.scan.header.frame_id}（雷達的固定 TF 有開嗎？）')
        s = self.scan
        return scan_to_points(s.ranges, s.angle_min, s.angle_increment, laser,
                              min_range=max(s.range_min, 0.1), max_range=min(s.range_max, self.a.max_range))

    # ---------------- 套用 ----------------
    def apply(self, cand, log=print):
        from cartographer_ros_msgs.srv import (FinishTrajectory, GetTrajectoryStates, StartTrajectory,
                                               TrajectoryQuery)
        a = self.a
        cfg_dir = a.config_dir
        if not cfg_dir:
            from ament_index_python.packages import get_package_share_directory
            cfg_dir = os.path.join(get_package_share_directory('my_cartographer_config'), 'config')
        tracking = a.tracking_frame or poses.tracking_frame_from_lua(cfg_dir, a.config_basename) or a.base_frame
        base_tracking = (0.0, 0.0, 0.0)
        if tracking != a.base_frame:
            base_tracking = self.lookup(a.base_frame, tracking)
            if base_tracking is None:
                raise RuntimeError(f'找不到 TF {a.base_frame}→{tracking}（Cartographer 追蹤的是 {tracking}）')

        st = self.call(GetTrajectoryStates, '/get_trajectory_states',
                       GetTrajectoryStates.Request()).trajectory_states
        states = dict(zip(st.trajectory_id, st.trajectory_state))
        frozen = sorted(t for t, s in states.items() if s == TRAJ_FROZEN)
        if not frozen:
            raise RuntimeError(f'Cartographer 沒有載入凍結的地圖（軌跡狀態 {states}）；要用 -load_frozen_state=true 載入 .pbstream')
        q = TrajectoryQuery.Request()
        q.trajectory_id = frozen[0]
        traj = self.call(TrajectoryQuery, '/trajectory_query', q).trajectory
        ref = (0.0, 0.0, 0.0)
        if traj:
            p = traj[0].pose
            ref = (p.position.x, p.position.y, poses.yaw_of(p.orientation))
        ip = poses.initial_pose(cand.as_tuple(), base_tracking, ref)
        log(f'追蹤座標 {tracking}（base_link→{tracking} = {base_tracking[0]:.3f}, {base_tracking[1]:.3f}, '
            f'{math.degrees(base_tracking[2]):.1f}°）；地圖軌跡 {frozen[0]} 的起點 = '
            f'({ref[0]:.3f}, {ref[1]:.3f}, {math.degrees(ref[2]):.1f}°)')

        for t, s in sorted(states.items()):
            if s == TRAJ_ACTIVE:
                r = FinishTrajectory.Request()
                r.trajectory_id = t
                res = self.call(FinishTrajectory, '/finish_trajectory', r, timeout=30.0)
                log(f'結束舊的定位軌跡 {t}：code={res.status.code} {res.status.message}')
        req = StartTrajectory.Request()
        req.configuration_directory = cfg_dir
        req.configuration_basename = a.config_basename
        req.use_initial_pose = True
        req.initial_pose.position.x, req.initial_pose.position.y = float(ip[0]), float(ip[1])
        req.initial_pose.orientation.z = math.sin(ip[2] / 2.0)
        req.initial_pose.orientation.w = math.cos(ip[2] / 2.0)
        req.relative_to_trajectory_id = frozen[0]
        res = self.call(StartTrajectory, '/start_trajectory', req)
        if res.status.code != 0:
            raise RuntimeError(f'start_trajectory 失敗：code={res.status.code} {res.status.message}')
        log(f'已開始新的定位軌跡 {res.trajectory_id}')

    def verify(self, rl, cand, log=print):
        """等 Cartographer 發出 map→base_link，檢查位置和雷達吻合程度。"""
        a = self.a
        t0 = time.monotonic()
        pose = None
        while time.monotonic() - t0 < a.verify_wait:
            time.sleep(0.5)
            pose = self.lookup(a.map_frame, a.base_frame, max_age=1.0)
            if pose is not None and time.monotonic() - t0 >= a.settle:
                break
        if pose is None:
            log(f'⚠ {a.verify_wait:.0f} 秒內沒有看到 TF {a.map_frame}→{a.base_frame}：定位還沒開始輸出（/scan、IMU 有在送嗎？）')
            return False
        self.scan = None
        pts = self.scan_points(5.0)
        sc = rl.score(pts, pose)
        d = math.hypot(pose[0] - cand.x, pose[1] - cand.y)
        dyaw = abs(math.degrees(poses.wrap(pose[2] - cand.yaw)))
        ok = sc >= a.min_score and d < 0.5 and dyaw < 20.0
        log(f'{"✔" if ok else "⚠"} Cartographer 目前位置 ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f}°)，'
            f'雷達吻合度 {sc:.2f}，跟找到的位置差 {d:.2f} m / {dyaw:.0f}°')
        return ok


def parse(argv):
    p = argparse.ArgumentParser(description='全域重定位（不需要 GUI）')
    p.add_argument('--map', default='', help='.yaml / .pbstream / 資料夾；不給 = 最新收到的地圖包')
    p.add_argument('--received-dir', default='~/maps/v2v_received')
    p.add_argument('--dry-run', action='store_true', help='只找位置，不送給 Cartographer')
    p.add_argument('--pick', type=int, default=0, help='直接用第 N 個候選（1 = 分數最高）')
    p.add_argument('--force', action='store_true', help='有歧義或分數偏低也套用第一名')
    p.add_argument('--wait', type=float, default=30.0, help='等雷達 / Cartographer 服務的秒數')
    p.add_argument('--min-score', type=float, default=0.55)
    p.add_argument('--max-range', type=float, default=8.0)
    p.add_argument('--scan-topic', default='/scan')
    p.add_argument('--map-frame', default='map')
    p.add_argument('--base-frame', default='base_link')
    p.add_argument('--tracking-frame', default='', help='不給 = 從 lua 設定讀')
    p.add_argument('--config-dir', default='', help='不給 = my_cartographer_config 的 config 資料夾')
    p.add_argument('--config-basename', default='hokuyo_2d_localization.lua')
    p.add_argument('--no-verify', action='store_true')
    p.add_argument('--verify-wait', type=float, default=15.0)
    p.add_argument('--settle', type=float, default=4.0, help='套用後等幾秒再檢查')
    return p.parse_args(argv)


def run(a, log=print):
    m = poses.find_map(a.map, a.received_dir)
    log(f'地圖：{m["yaml"]}')
    rl = Relocalizer(GridMap.from_yaml(m['yaml']))
    r = Reloc(a)
    pts = r.scan_points(a.wait)
    log(f'用 {len(pts)} 個雷達點跟地圖比對…')
    t0 = time.monotonic()
    cands = rl.search(pts)
    level, why = assess(cands, good=a.min_score)
    log(f'比對完成（{time.monotonic() - t0:.1f} 秒）：{why}')
    for i, c in enumerate(cands[:5]):
        log(f'  候選 {i + 1}: ({c.x:.2f}, {c.y:.2f}) {math.degrees(c.yaw):.0f}°  分數 {c.score:.2f}')
    if not cands:
        return 2
    if a.pick:
        if not 1 <= a.pick <= len(cands):
            raise RuntimeError(f'--pick {a.pick} 超出範圍（只有 {len(cands)} 個候選）')
        cand = cands[a.pick - 1]
    elif level == 'ok' or a.force:
        cand = cands[0]
    else:
        log('✘ 沒有套用：' + ('賽道有長得很像的地方，把車子換個位置 / 方向再試，或用 --pick N 指定。'
                          if level == 'ambiguous' else
                          '雷達看到的跟地圖不像：車子在地圖範圍內嗎？地圖選對了嗎？（--force 可以強制套用）'))
        return 2
    if a.dry_run:
        log(f'（--dry-run）會套用 ({cand.x:.2f}, {cand.y:.2f}, {math.degrees(cand.yaw):.0f}°)')
        return 0
    r.apply(cand, log)
    if a.no_verify:
        return 0
    return 0 if r.verify(rl, cand, log) else 2


def main(argv=None):
    args = rclpy.utilities.remove_ros_args(sys.argv if argv is None else argv)[1:]
    a = parse(args)
    rclpy.init()
    try:
        code = run(a)
    except (RuntimeError, FileNotFoundError, ValueError) as e:
        print(f'✘ {e}')
        code = 1
    except KeyboardInterrupt:
        code = 1
    # 背景 spin 執行緒還在跑時做 rclpy 的正常收尾偶爾會 abort（結束碼變成 250），
    # 結果已經印出來了，直接結束行程。
    sys.stdout.flush()
    os._exit(code)


if __name__ == '__main__':
    main()
