"""overtaking_decision（可調路徑有效期版）：overtaking_ros2 的 OvertakingDecision，只把 MAX_PLAN_AGE 改成參數。

2026-12-12 起底層換成 overtake（f1tenth_benchmarks 9b24294）的決策：安全候選改用
WeightedFastCostPolicyV1 加權成本選路 + 同側遲滯（cost_weights / cost_scales_m /
cost_clearance_ref_m / cost_switch_margin 由上層 OvertakingDecision 宣告，launch 可覆寫）。
這個包裝只加實車需要的三件事：路徑有效期、兩車間距、兩車各自的車身。

原版寫死 0.25 s：決策選出的路徑在「狀態時間 + 0.25 s」後過期。狀態送到決策時已經 ~40-60 ms 舊，
只要連續一輪沒算完（no_timely_plan），Pure Pursuit 手上的路徑就過期、輸出零速，車子一頓一頓。
每條路徑在選擇時都做過 2 s 的單車模型 rollout 與碰撞檢查，沿用到 0.35 s 仍在驗證過的範圍內。
參數 max_plan_age（秒），launch 預設 0.35；設回 0.25 = 原版行為。
"""
import rclpy
from rclpy.executors import ExternalShutdownException

import overtaking_ros2.overtaking_decision as OD
from f1tenth_overtaking_core.collision.discs import ThreeDiscBody
from f1tenth_overtaking_core.overtaking.rollout import SingleTrackRollout as _Rollout


class TunableDecision(OD.OvertakingDecision):
    def __init__(self):
        super().__init__()
        self.declare_parameter('max_plan_age', OD.MAX_PLAN_AGE)
        age = float(self.get_parameter('max_plan_age').value)
        if not 0.1 <= age <= 0.5:
            raise ValueError('max_plan_age 必須在 0.1 ~ 0.5 秒')
        OD.MAX_PLAN_AGE = age          # select() 在背景執行緒讀這個模組常數
        self.get_logger().info(f'路徑有效期 max_plan_age = {age:.2f} s')
        # 兩車車身之間要保留的距離。原版寫死 0.05 m（模擬用）；實車有定位誤差、追蹤誤差、
        # 對方位置延遲，所以做成參數。
        self.declare_parameter('pair_clearance', 0.05)
        self.pair_clearance = float(self.get_parameter('pair_clearance').value)
        if not 0.0 <= self.pair_clearance <= 0.5:
            raise ValueError('pair_clearance 必須在 0 ~ 0.5 m')
        # 兩台車各自的車身尺寸。原版兩台都用地圖資產裡的同一組（0.51 x 0.27 m）。0 = 沿用資產的值。
        self.sizes = {}
        for name in ('ego_length', 'ego_width', 'lead_length', 'lead_width'):
            self.declare_parameter(name, 0.0)
            value = float(self.get_parameter(name).value)
            if value and not 0.1 <= value <= 1.0:
                raise ValueError(f'{name} 必須在 0.1 ~ 1.0 m（0 = 用地圖資產的值）')
            self.sizes[name] = value
        self.rollout_clearance = self.pair_clearance
        node = self

        class Rollout(_Rollout):       # select() 每一輪都用寫死的 0.05 建一個，這裡換掉
            def __init__(self, *args, **kwargs):
                kwargs['pair_clearance'] = node.rollout_clearance
                super().__init__(*args, **kwargs)
        OD.SingleTrackRollout = Rollout
        self.get_logger().info(f'兩車車身間距 pair_clearance = {self.pair_clearance:.2f} m')
        if getattr(self, 'geometry', None) is not None:
            self.apply_bodies()

    def receive_map(self, msg):
        super().receive_map(msg)
        if self.geometry is not None and hasattr(self, 'sizes'):
            self.apply_bodies()

    def apply_bodies(self):
        """自車、前車用各自的車身（三個圓盤）；原版兩台共用一個。

        rollout 的車距 = 圓心距 - 2 * 自車半徑，selector 的並排門檻 = 2 * 前車半徑 + 間距，
        所以兩邊的間距各補上半徑差，讓實際門檻都是「自車半徑 + 前車半徑 + pair_clearance + 0.04」。
        """
        base = self.body                # 資產的車身（super().receive_map 剛建的）
        size = lambda name, default: self.sizes[name] or default   # noqa: E731
        ego = ThreeDiscBody(size('ego_length', base.length), size('ego_width', base.width))
        lead = ThreeDiscBody(size('lead_length', base.length), size('lead_width', base.width))
        self.body = ego                 # select() 把它交給 rollout：自車的車身（撞牆、撞車都用它）
        self.selector.body = lead       # selector 只用它算前車的圓盤位置
        self.rollout_clearance = self.pair_clearance + (lead.radius - ego.radius)
        self.selector.pair_margin = self.pair_clearance + .04 + (ego.radius - lead.radius)
        # 新版 selector 建立時會把車身半徑、門檻登記到選項摘要（加權成本選路的特徵來源），
        # 這裡改了車身與門檻，要重新登記，摘要與成本紀錄才會跟實際檢查用的一致。
        summary = getattr(self.selector, 'option_summary', None)
        if summary is not None:
            summary.bind_model(sample_dt_s=self.selector.sample_dt, body_radius_m=lead.radius,
                               pair_threshold_m=self.selector.pair_margin,
                               wall_threshold_m=self.selector.wall_margin)
        self.get_logger().info(
            f'車身：自車 {ego.length:.2f} x {ego.width:.2f} m，前車 {lead.length:.2f} x {lead.width:.2f} m；'
            f'並排時兩車中心至少相距 {ego.radius + lead.radius + self.pair_clearance + .04:.2f} m')


def main():
    rclpy.init()
    node = TunableDecision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.pool.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
