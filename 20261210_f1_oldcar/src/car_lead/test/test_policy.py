"""python3 -m pytest -q test   （不需要 ROS）"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from car_lead.policy import (PolicyConfig, Ramp, SpeedPolicy, V2V_OVERTAKING, V2V_REQUEST,  # noqa: E402
                             front_min_range, wrap_angle)


def steady(policy, t=0.0, **kw):
    """先讓通訊連續正常超過 peer_recover_s。"""
    policy.update(t, True, True, 0, None)
    return policy.update(t + policy.cfg.peer_recover_s + 0.01, True, True, **kw)


def test_cruise_when_link_ok():
    p = SpeedPolicy(PolicyConfig(cruise_speed=0.5, max_speed=0.6))
    assert steady(p, peer_state=0, gap=-1.0) == (0.5, 'cruise', '')


def test_cruise_never_exceeds_max_speed():
    p = SpeedPolicy(PolicyConfig(cruise_speed=0.9, max_speed=0.6))
    assert steady(p, peer_state=0, gap=None)[0] == 0.6


def test_peer_lost_stop_slow_ignore():
    for mode, want in (('stop', 0.0), ('slow', 0.3), ('ignore', 0.5)):
        p = SpeedPolicy(PolicyConfig(peer_lost_mode=mode, peer_lost_speed=0.3))
        v, m, why = p.update(10.0, False, None, None, None)
        assert v == want
        assert m == {'stop': 'peer_stop', 'slow': 'peer_slow', 'ignore': 'cruise'}[mode]
        assert (why == '對方離線') == (mode != 'ignore')


def test_map_mismatch_counts_as_lost():
    p = SpeedPolicy(PolicyConfig(peer_lost_mode='stop'))
    p.update(0.0, True, True, 0, None)
    v, m, why = p.update(5.0, True, False, 0, None)
    assert (v, m) == (0.0, 'peer_stop') and '地圖' in why


def test_recovery_needs_steady_link():
    p = SpeedPolicy(PolicyConfig(peer_lost_mode='stop', peer_recover_s=1.0))
    assert p.update(0.0, False)[1] == 'peer_stop'
    assert p.update(0.1, True, True, 0, None)[1] == 'peer_stop'      # 剛恢復
    assert p.update(0.6, True, True, 0, None)[1] == 'peer_stop'
    assert p.update(0.7, False)[1] == 'peer_stop'                    # 又斷：重新計時
    assert p.update(0.8, True, True, 0, None)[1] == 'peer_stop'
    assert p.update(1.5, True, True, 0, None)[1] == 'peer_stop'
    assert p.update(1.9, True, True, 0, None)[1] == 'cruise'


def test_yield_when_peer_overtaking_close_behind():
    p = SpeedPolicy(PolicyConfig(cruise_speed=0.5, yield_factor=0.7, yield_gap_behind=2.5))
    v, m, _ = steady(p, peer_state=V2V_OVERTAKING, gap=-1.0)
    assert m == 'yield' and v == pytest.approx(0.35)


def test_no_yield_when_far_or_disabled_or_only_following():
    p = SpeedPolicy(PolicyConfig(yield_gap_behind=2.5))
    assert steady(p, peer_state=V2V_OVERTAKING, gap=-4.0)[1] == 'cruise'
    p = SpeedPolicy(PolicyConfig(yield_enable=False))
    assert steady(p, peer_state=V2V_OVERTAKING, gap=-1.0)[1] == 'cruise'
    p = SpeedPolicy(PolicyConfig())
    assert steady(p, peer_state=V2V_REQUEST, gap=-1.0)[1] == 'cruise'
    p = SpeedPolicy(PolicyConfig(yield_on_request=True))
    assert steady(p, peer_state=V2V_REQUEST, gap=-1.0)[1] == 'yield'


def test_yield_holds_then_releases():
    p = SpeedPolicy(PolicyConfig(yield_hold_s=2.0))
    t = 2.0
    assert steady(p, peer_state=V2V_OVERTAKING, gap=-0.5)[1] == 'yield'
    t0 = p.cfg.peer_recover_s + 0.01
    assert p.update(t0 + 1.9, True, True, 4, 1.5)[1] == 'yield'      # 對方已超過去，還在維持時間內
    assert p.update(t0 + t + 0.1, True, True, 4, 1.5)[1] == 'cruise'


def test_yield_floor_not_above_cruise():
    p = SpeedPolicy(PolicyConfig(cruise_speed=0.2, yield_min_speed=0.25))
    assert steady(p, peer_state=V2V_OVERTAKING, gap=None)[0] == pytest.approx(0.2)


def test_yield_without_gap_information():
    p = SpeedPolicy(PolicyConfig())
    assert steady(p, peer_state=V2V_OVERTAKING, gap=None)[1] == 'yield'


def test_ramp_limits_accel_and_decel():
    r = Ramp()
    for _ in range(20):                      # 1 秒，加速度 0.3
        v = r.step(0.5, 0.05, 0.3, 0.5)
    assert v == pytest.approx(0.3)
    for _ in range(40):
        v = r.step(0.5, 0.05, 0.3, 0.5)
    assert v == pytest.approx(0.5)
    v = r.step(0.0, 0.05, 0.3, 0.5)
    assert v == pytest.approx(0.475)         # 一步最多降 0.025
    for _ in range(30):
        v = r.step(0.0, 0.05, 0.3, 0.5)
    assert v == 0.0


def test_ramp_ignores_huge_dt():
    r = Ramp()
    assert r.step(1.0, 5.0, 0.3, 0.5) == pytest.approx(0.06)


def test_config_update_validates():
    c = PolicyConfig()
    n = c.updated({'cruise_speed': 0.4, 'yield_enable': False, 'peer_lost_mode': 'slow', 'unknown': 1})
    assert (n.cruise_speed, n.yield_enable, n.peer_lost_mode) == (0.4, False, 'slow')
    assert c.cruise_speed == 0.5             # 原本的不變
    for bad in ({'cruise_speed': 'fast'}, {'cruise_speed': True}, {'yield_enable': 1},
                {'peer_lost_mode': 'fly'}, {'accel': 0}, {'yield_factor': 1.5}, {'max_speed': 9.0},
                {'cruise_speed': float('nan')}):
        with pytest.raises(ValueError):
            c.updated(bad)


def test_front_min_range():
    n = 181                                  # -90° ~ +90°，每度一點
    inc = math.radians(1.0)
    r = [2.0] * n
    assert front_min_range(r, -math.pi / 2, inc, math.radians(12)) == 2.0
    r[90] = 0.2                              # 正前方 1 個雜點：忽略
    assert front_min_range(r, -math.pi / 2, inc, math.radians(12)) == 2.0
    r[88] = r[89] = r[91] = 0.25             # 一小片障礙
    assert front_min_range(r, -math.pi / 2, inc, math.radians(12)) == 0.25
    r = [2.0] * n
    r[10] = r[11] = r[12] = r[13] = 0.1      # 側面的牆不算
    assert front_min_range(r, -math.pi / 2, inc, math.radians(12)) == 2.0
    assert front_min_range([float('inf'), float('nan'), 0.0], 0.0, 0.01, 1.0) == float('inf')


def test_wrap_angle():
    assert wrap_angle(math.radians(190)) == pytest.approx(math.radians(-170))
    assert wrap_angle(math.radians(-190)) == pytest.approx(math.radians(170))
