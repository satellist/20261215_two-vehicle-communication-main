"""On-car planning with live inputs. All defaults resolve inside the installation."""
import json
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from overtaking_ros2.map_assets import verify_bundle


# Used only when the opponent publishes positions with an assumed forward speed.
DEFAULT_OPPONENT_SPEED_MPS = 0.6


def _resolve_numba_cache_dir(requested):
    candidates = []
    if requested:
        candidates.append(Path(requested).expanduser())
    elif os.environ.get('NUMBA_CACHE_DIR'):
        candidates.append(Path(os.environ['NUMBA_CACHE_DIR']).expanduser())
    else:
        candidates.append(Path.home() / '.cache' / 'f1tenth_overtaking_numba')
        candidates.append(Path(tempfile.gettempdir()) / f'f1tenth_overtaking_numba_{os.getuid()}')
    for candidate in candidates:
        try:
            candidate.mkdir(parents=True, exist_ok=True)
            if os.access(candidate, os.W_OK):
                return str(candidate)
        except OSError:
            continue
    return ''


def nodes(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    root, map_id, bundle_id = Path(value('maps_root')), value('map_id'), value('bundle_id')
    expected = value('manifest_sha256')
    if not expected:
        expected = {'my_map': '78cef9de7764a7ce9fdd57da008e9c1e8d8060b8893214929f26a9ba1099011c',
                    'new': '3f0652e4ab448e5c890c77939ec167eb15b704444dadba9f52aee4f1b4486fd7'}.get(map_id)
    manifest = verify_bundle(root, map_id, bundle_id, expected)
    bundle = root / map_id / bundle_id
    config = json.loads((bundle / manifest['planning_report']).read_text())
    model_file = value('model_file')
    model = yaml.safe_load(Path(model_file).read_text())
    frame, other = value('ego_body_frame'), value('opponent_body_frame')
    common = dict(maps_root=str(root), manifest_sha256=expected)
    geometry_id = manifest['geometry_id']
    substeps_arg = value('integration_substeps').strip()
    integration_substeps = int(substeps_arg) if substeps_arg else (10 if map_id == 'new' else 1)
    if integration_substeps < 1:
        raise ValueError('integration_substeps must be a positive integer')
    cost_switch_margin = float(value('cost_switch_margin'))
    # Prevent OpenBLAS/OMP thread oversubscription across 5 concurrent Python
    # nodes on Jetson ARM64 cores and persist compiled Numba machine code.
    runtime_env = {
        'OPENBLAS_NUM_THREADS': '1',
        'OMP_NUM_THREADS': '1',
        'MKL_NUM_THREADS': '1',
        'NUMEXPR_NUM_THREADS': '1',
        'NUMBA_NUM_THREADS': '1',
    }
    cache_dir = _resolve_numba_cache_dir(value('numba_cache_dir').strip())
    if cache_dir:
        runtime_env['NUMBA_CACHE_DIR'] = cache_dir

    def node(name, params, *, package='overtaking_ros2', executable=None):
        return Node(package=package, executable=executable or name, name=name, namespace='overtaking',
                    parameters=[params], additional_env=runtime_env, output='screen')

    actions = [
        node('map_assets', dict(common, map_id=map_id, bundle_id=bundle_id)),
        node('path_generation', dict(common, model_file=model_file)),
        node('overtaking_decision', dict(
            common, model_file=model_file, ego_body_frame=frame,
            integration_substeps=integration_substeps,
            cost_switch_margin=cost_switch_margin)),
        node('pure_pursuit', dict(path_source='target_path', base_frame=frame,
            geometry_id=geometry_id, control_period=.05, target_max_age=.25, pose_max_age=.15,
            lookahead=config['pp_lookahead_m'], speed=config['speed_mps'],
            wheelbase=model['lf'] + model['lr'], max_steering=min(-model['s_min'], model['s_max'])),
            package='car_control', executable='pure_pursuit_tf'),
    ]
    if value('start_relative_state').lower() == 'true':
        actions.append(node('relative_state', dict(
            geometry_id=geometry_id, geometry_dir=str(bundle / 'geometry'),
            domain_dir=str(bundle / 'domain'),
            map_yaml=str(bundle / manifest['map_yaml']), ego_body_frame=frame,
            opponent_body_frame=other, ego_odom=value('ego_odom'), opponent_odom=value('opponent_odom'),
            opponent_input_mode=value('opponent_input_mode'), opponent_point_topic=value('opponent_point_topic'),
            opponent_speed_mps=float(value('opponent_speed_mps')),
            steering_topic=value('steering_topic'), max_speed_mps=float(value('max_tracking_speed_mps')))))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('overtaking_ros2'))
    defaults = dict(maps_root=str(share / 'maps'), map_id='my_map', bundle_id='v1', manifest_sha256='',
        model_file=str(share / 'config/vehicle_model.yaml'), ego_body_frame='base_link',
        opponent_body_frame='opponent/base_link', ego_odom='/overtaking/input/ego_odom',
        opponent_odom='/overtaking/input/opponent_odom', steering_topic='/overtaking/input/steering',
        opponent_input_mode='odometry', opponent_point_topic='/overtaking/input/opponent_point',
        opponent_speed_mps=str(DEFAULT_OPPONENT_SPEED_MPS), start_relative_state='true',
        max_tracking_speed_mps='3.0', integration_substeps='', cost_switch_margin='0.0',
        numba_cache_dir='')
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v,
        **({'choices': ['true', 'false']} if k == 'start_relative_state' else {}))
        for k, v in defaults.items()] + [OpaqueFunction(function=nodes)])
