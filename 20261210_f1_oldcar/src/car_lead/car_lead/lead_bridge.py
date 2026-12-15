"""lead_bridge：car_control 的 drive_to_vesc_bridge + 看門狗 + 可調參數。

原本的 drive_to_vesc_bridge.py 沒有修改；這裡繼承它，換算公式完全一樣，只多了：
    1. 舵機 / 車速換算值改成 ROS 參數（GUI 可以填），預設值 = 原本寫死的值
    2. 看門狗：/drive 超過 drive_timeout 沒有新指令就主動送停車
       （原本的橋接在上游程式當掉時，VESC 會一直維持最後一個轉速）
    3. Ctrl+C / kill 結束前送停車

不要跟原本的 drive_to_vesc_bridge 同時開（兩個都會訂閱 /drive、發布 /commands/*）。
"""
import signal

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64

from car_control.drive_to_vesc_bridge import DriveToVescBridge


class LeadBridge(DriveToVescBridge):
    def __init__(self):
        super().__init__()
        p = self.declare_parameter
        p('servo_left', float(self.servo_left))
        p('servo_center', float(self.servo_center))
        p('servo_right', float(self.servo_right))
        p('max_steering', float(self.max_steering))
        p('invert_steering', bool(self.invert_steering))
        p('speed_to_erpm_gain', float(self.speed_to_erpm_gain))
        p('max_erpm', float(self.max_erpm))
        p('speed_direction', float(self.speed_direction))
        p('drive_timeout', 0.25)      # 秒
        p('stop_repeat', 20)          # 逾時後連續送幾次停車（20 Hz -> 約 1 秒），之後放手讓搖桿可以接

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        left, center, right = float(g('servo_left')), float(g('servo_center')), float(g('servo_right'))
        if not 0.0 <= left < center < right <= 1.0:
            raise ValueError('舵機參數要符合 0 <= servo_left < servo_center < servo_right <= 1')
        if float(g('max_steering')) <= 0 or float(g('speed_to_erpm_gain')) == 0 or float(g('max_erpm')) <= 0:
            raise ValueError('max_steering、max_erpm 要大於 0，speed_to_erpm_gain 不能是 0')
        self.servo_left, self.servo_center, self.servo_right = left, center, right
        self.max_steering = float(g('max_steering'))
        self.invert_steering = bool(g('invert_steering'))
        self.speed_to_erpm_gain = float(g('speed_to_erpm_gain'))
        self.max_erpm = float(g('max_erpm'))
        self.speed_direction = -1.0 if float(g('speed_direction')) < 0 else 1.0
        self.drive_timeout = float(g('drive_timeout'))
        self.stop_repeat = int(g('stop_repeat'))

        self.last_drive_t = None
        self.stop_sent = 0
        self.create_timer(0.05, self.watchdog)
        self.get_logger().info(
            f'lead_bridge：舵機 {left:.3f} / {center:.3f} / {right:.3f}，最大轉角 {self.max_steering:.2f} rad，'
            f'換算值 {self.speed_to_erpm_gain:.1f}，ERPM 上限 {self.max_erpm:.0f}，'
            f'看門狗 {self.drive_timeout:.2f} s')

    def publish_stop(self):
        # 速度模式下 ERPM = 0 會讓 VESC 主動把馬達維持在 0 轉（剎車），不是滑行
        self.servo_pub.publish(Float64(data=self.servo_center))
        self.motor_pub.publish(Float64(data=0.0))

    def watchdog(self):
        if self.last_drive_t is None:
            return
        dt = (self.get_clock().now() - self.last_drive_t).nanoseconds * 1e-9
        if dt < self.drive_timeout:
            return
        # 逾時後只送一段時間，避免一直佔住 /commands/* 而影響搖桿
        if self.stop_sent < self.stop_repeat:
            if self.stop_sent == 0:
                self.get_logger().warn(f'/drive 超過 {self.drive_timeout} s 沒有指令，停車')
            self.publish_stop()
            self.stop_sent += 1

    def drive_callback(self, msg):
        self.last_drive_t = self.get_clock().now()
        self.stop_sent = 0
        super().drive_callback(msg)


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    # 自己處理 Ctrl+C / kill，確保關閉前還能送出停車指令
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = LeadBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.last_drive_t is not None:     # 這個橋接送過指令才需要收尾
            for _ in range(5):
                node.publish_stop()
            node.get_logger().info('關閉前已送出停車指令')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
