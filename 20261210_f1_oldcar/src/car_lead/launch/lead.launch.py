"""前車自走（沿中心線）+ 雙車協調。

    ros2 launch car_lead lead.launch.py centerline_csv:=/path/to/xxx_centerline.csv \
        speed_to_erpm_gain:=4614.0 [cruise_speed:=0.5] [max_speed:=0.6] [peer_lost_mode:=stop] …

會啟動三個節點：
    lead_bridge       /drive -> VESC（原本的 drive_to_vesc_bridge + 看門狗）；start_bridge:=false 可以不開
    pure_pursuit      car_control 原本的 Pure Pursuit（沒有改），輸出 remap 到 /lead/drive
    lead_supervisor   啟用開關、安全檢查、速度策略 -> /drive

前提：感測器、定位（TF map->base_link）已經在跑；雙車測試時 car_v2v 也要在跑。
預設不會控制車子：lead_supervisor 要持續收到 /lead/enable = True（GUI 的「啟用」開關）。
不用 GUI 時：ros2 topic pub -r 5 /lead/enable std_msgs/msg/Bool "{data: true}"（Ctrl+C 就停）。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# (名稱, 預設值, 型別, 說明)
ARGS = [
    ('centerline_csv', '', str, '中心線 CSV（跟 car_v2v 用同一條；兩台車要一樣）'),
    ('start_bridge', 'true', str, '啟動 lead_bridge；已經有別的 drive_to_vesc_bridge 在跑時填 false'),
    # 速度
    ('cruise_speed', '0.5', float, '巡航速度 m/s（後車建議 0.5，之後最多 0.6）'),
    ('max_speed', '0.6', float, '速度硬上限 m/s'),
    ('accel', '0.3', float, '加速度上限 m/s²'),
    ('decel', '0.5', float, '減速度上限 m/s²'),
    # Pure Pursuit
    ('lookahead', '0.5', float, 'Pure Pursuit 前視距離 m'),
    ('wheelbase', '0.33', float, '軸距 m'),
    ('max_steering', '0.42', float, '最大轉角 rad（Pure Pursuit 和橋接用同一個值）'),
    # 雙車
    ('peer_lost_mode', 'stop', str, '對方離線 / 地圖不一致時：stop 平順停車、slow 降速、ignore 不管（單車測試）'),
    ('peer_lost_speed', '0.3', float, 'peer_lost_mode=slow 時的速度 m/s'),
    ('peer_recover_s', '1.0', float, '通訊恢復後連續正常多久才回到巡航'),
    ('yield_enable', 'true', bool, '對方超車中時降速'),
    ('yield_on_request', 'false', bool, '對方跟車 / 準備超車時也降速'),
    ('yield_factor', '0.7', float, '降速到巡航速度的幾成'),
    ('yield_min_speed', '0.25', float, '降速下限 m/s'),
    ('yield_gap_behind', '2.5', float, '對方在後方幾公尺內才降速'),
    ('yield_gap_ahead', '1.0', float, '對方超到前方幾公尺內仍維持降速'),
    ('yield_hold_s', '2.0', float, '條件消失後再維持降速幾秒'),
    # 安全
    ('pose_max_age', '0.3', float, '定位超過幾秒沒更新就停車'),
    ('max_offtrack', '0.5', float, '離中心線超過幾公尺就停車；0 = 不檢查'),
    ('heading_max_deg', '100.0', float, '車頭跟中心線方向差超過幾度就停車；0 = 不檢查'),
    ('front_stop_dist', '0.30', float, '正前方幾公尺內有障礙就停車；0 = 不用雷達防撞'),
    ('front_half_angle_deg', '12.0', float, '正前方的範圍 ±度'),
    ('reverse_guard', 'true', bool, '指令往前但車子倒退時停車並鎖住'),
    # 底盤（預設 = car_control/drive_to_vesc_bridge.py 原本寫死的值，除了換算值）
    ('speed_to_erpm_gain', '4614.0', float, '車速 -> ERPM；跟 car_v2v 用同一個值（含正負號）'),
    ('max_erpm', '6000.0', float, 'ERPM 上限'),
    ('servo_left', '0.15', float, '舵機最左'),
    ('servo_center', '0.50', float, '舵機中位'),
    ('servo_right', '0.85', float, '舵機最右'),
    ('invert_steering', 'false', bool, '左右相反時填 true'),
    ('drive_timeout', '0.25', float, '橋接看門狗：/drive 多久沒指令就停車'),
]
TYPE = {name: typ for name, _, typ, _ in ARGS}


def val(name):
    return ParameterValue(LaunchConfiguration(name), value_type=TYPE[name])


def params(*names):
    return {n: val(n) for n in names}


def generate_launch_description():
    decl = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, _, h in ARGS]
    bridge = Node(
        package='car_lead', executable='lead_bridge', name='drive_to_vesc_bridge', output='screen',
        condition=IfCondition(LaunchConfiguration('start_bridge')),
        parameters=[params('servo_left', 'servo_center', 'servo_right', 'max_steering', 'invert_steering',
                           'speed_to_erpm_gain', 'max_erpm', 'drive_timeout')])
    pursuit = Node(
        package='car_control', executable='pure_pursuit_tf', name='pure_pursuit', output='screen',
        # 原本的 Pure Pursuit 用固定速度；這裡給它上限值，實際速度由 lead_supervisor 決定
        parameters=[{'waypoint_csv': val('centerline_csv'), 'speed': val('max_speed'),
                     **params('lookahead', 'wheelbase', 'max_steering')}],
        remappings=[('/ackermann_cmd', '/lead/drive')])
    supervisor = Node(
        package='car_lead', executable='lead_supervisor', name='lead_supervisor', output='screen',
        parameters=[params(
            'centerline_csv', 'cruise_speed', 'max_speed', 'accel', 'decel', 'peer_lost_mode',
            'peer_lost_speed', 'peer_recover_s', 'yield_enable', 'yield_on_request', 'yield_factor',
            'yield_min_speed', 'yield_gap_behind', 'yield_gap_ahead', 'yield_hold_s', 'pose_max_age',
            'max_offtrack', 'heading_max_deg', 'front_stop_dist', 'front_half_angle_deg', 'reverse_guard',
            'speed_to_erpm_gain')])
    return LaunchDescription(decl + [bridge, pursuit, supervisor])
