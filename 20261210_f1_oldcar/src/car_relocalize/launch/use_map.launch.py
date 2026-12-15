"""用一份共用地圖定位 + 雙車通訊，車子可以放在賽道任何位置（不需要 GUI）。

    ros2 launch car_relocalize use_map.launch.py                         # 最新收到的地圖包
    ros2 launch car_relocalize use_map.launch.py map:=/path/to/map.pbstream speed_to_erpm_gain:=4614.0

前提：雷達、VESC、固定 TF 已經在跑（各車自己的 robot.launch.py）。
這個 launch 會啟動：
  1. Cartographer 純定位，載入那份 .pbstream（用這台車自己的 my_cartographer_config：
     有 frozen_map.launch.py 就用它，否則用 localization.launch.py）
  2. car_v2v 的 v2v_bridge（帶地圖指紋和同一包裡的中心線；start_v2v:=false 可以不開）
  3. relocalize：拿一幀雷達找出車子在地圖上的位置，交給 Cartographer
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    from car_relocalize.poses import find_map
    val = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    m = find_map(val('map'), val('received_dir'))
    out = [LogInfo(msg=f'[use_map] 地圖 {m["pbstream"]}　中心線 {m["centerline"] or "（沒有）"}')]

    carto = os.path.join(get_package_share_directory('my_cartographer_config'), 'launch')
    if os.path.isfile(os.path.join(carto, 'frozen_map.launch.py')):
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(carto, 'frozen_map.launch.py')),
            launch_arguments={'pbstream': m['pbstream']}.items()))
    elif os.path.isfile(os.path.join(carto, 'localization.launch.py')):
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(carto, 'localization.launch.py')),
            launch_arguments={'map': m['pbstream']}.items()))
    else:
        raise RuntimeError('my_cartographer_config 裡沒有 frozen_map.launch.py 或 localization.launch.py')

    if val('start_v2v').lower() == 'true':
        try:
            v2v = os.path.join(get_package_share_directory('car_v2v'), 'launch', 'v2v.launch.py')
            args = {'map_file': m['pbstream'], 'speed_to_erpm_gain': val('speed_to_erpm_gain')}
            if m['centerline']:
                args['centerline_csv'] = m['centerline']
            out.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(v2v),
                                                launch_arguments=args.items()))
        except PackageNotFoundError:
            out.append(LogInfo(msg='[use_map] 沒有 car_v2v 套件，不啟動雙車通訊'))

    cmd = ['ros2', 'run', 'car_relocalize', 'relocalize', '--map', m['yaml'], '--wait', '40']
    if val('force').lower() == 'true':
        cmd.append('--force')
    # 等 Cartographer 把地圖載完再找位置
    out.append(TimerAction(period=3.0, actions=[ExecuteProcess(cmd=cmd, output='screen')]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='.pbstream / .yaml / 資料夾；空 = 最新收到的地圖包'),
        DeclareLaunchArgument('received_dir', default_value='~/maps/v2v_received'),
        DeclareLaunchArgument('start_v2v', default_value='true'),
        DeclareLaunchArgument('speed_to_erpm_gain', default_value='4532.8',
                              description='這台車的 ERPM 換算值（雙車通訊送車速用）'),
        DeclareLaunchArgument('force', default_value='false', description='位置有歧義也套用第一名'),
        OpaqueFunction(function=setup),
    ])
