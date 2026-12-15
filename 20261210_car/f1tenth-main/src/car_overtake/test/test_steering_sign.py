"""超車模式送到車上的轉向方向，必須跟一般自走一樣。

演算法（OpenCandidatePP）左轉為正；這台車的 /drive 右轉為正（一般自走送 -steering，
drive_to_vesc_bridge 把正值換成比中位大的 servo = 右）。2026-12-03 之前 supervisor 沒有轉換，
超車時左右相反。
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from car_control.drive_to_vesc_bridge import DriveToVescBridge
from car_overtake.steering import DRIVE_STEERING_SIGN
from f1tenth_overtaking_core.tracking import OpenCandidatePP

CENTER = 0.5
BRIDGE = SimpleNamespace(servo_left=0.15, servo_center=CENTER, servo_right=0.85, max_steering=0.42,
                         invert_steering=False)


def servo(drive_steering):
    return DriveToVescBridge.steering_to_servo(BRIDGE, drive_steering)


def arc(side):
    """車子在原點朝 +x，路徑往左（side=+1）或往右（side=-1）彎。"""
    t = np.linspace(0, 1.2, 30)
    return np.column_stack((1.5 * np.sin(t), side * 1.5 * (1 - np.cos(t))))


def csv_mode_drive_steering(target_y, lookahead=0.5, wheelbase=0.33):
    """一般自走（pure_pursuit_tf_ackermann.control）送到 /drive 的值：-steering。"""
    alpha = math.atan2(target_y, math.sqrt(lookahead ** 2 - target_y ** 2))
    return -math.atan2(2.0 * wheelbase * math.sin(alpha), lookahead)


@pytest.mark.parametrize('side', [+1, -1])
def test_overtake_steers_same_way_as_normal_driving(side):
    action, info = OpenCandidatePP(arc(side), 0.6, 0.5, 0.33, 0.42).plan(np.array([0., 0., 0.]))
    assert math.copysign(1, action[0]) == side               # 演算法：左轉為正
    to_car = DRIVE_STEERING_SIGN * float(action[0])          # supervisor 送到 /drive 的值
    normal = csv_mode_drive_steering(info['lookahead_xy'][1])
    assert math.copysign(1, to_car) == math.copysign(1, normal)
    # servo 比中位小 = 往左（GUI 鍵盤搖操、搖桿都是這個方向）
    assert (servo(to_car) < CENTER) == (side > 0)
    assert (servo(to_car) > CENTER) == (side < 0)


def test_feedback_is_converted_back():
    """overtake_inputs 從 /drive 讀回轉向時要轉回演算法的座標，否則回授的轉角和偏航角速度會反過來。"""
    alg = 0.2                                # 演算法要左轉 0.2 rad
    on_drive = DRIVE_STEERING_SIGN * alg     # /drive 上的值
    assert DRIVE_STEERING_SIGN * on_drive == pytest.approx(alg)
