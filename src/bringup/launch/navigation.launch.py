"""统一建图、先验、里程计、在线 SLAM 启动入口。"""
import math
import os
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share(package, name):
    return str(Path(get_package_share_directory(package)) / name)


def rotation(rpy):
    cr, cp, cy = map(math.cos, rpy)
    sr, sp, sy = map(math.sin, rpy)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def nav_params(mode, cfg, sim):
    # Nav2 的两个代价地图节点分别位于各自命名空间，使用同一份车体尺寸。
    nav = yaml.safe_load(Path(share('nav2_config', 'config/nav2.yaml')).read_text())
    common = nav.pop('costmap')
    radius = math.hypot(cfg['half_length'], cfg['half_width'])
    margin = float(cfg.get('planning_margin', 0.02))
    inflation = float(cfg.get('inflation_radius', common['inflation_layer']['inflation_radius']))
    # 兼容旧的相对膨胀余量。遥控停车、减速参数不再参与导航计算。
    if 'inflation_radius' not in cfg and 'inflation_margin' in cfg:
        extra = float(cfg['inflation_margin'])
        if not math.isfinite(extra) or extra < 0:
            raise ValueError('膨胀余量应为非负数')
        inflation = radius + extra
    if not all(math.isfinite(v) and v >= 0 for v in (margin, inflation)):
        raise ValueError('规划余量和膨胀半径应为非负数')
    common.update(robot_radius=radius + margin, use_sim_time=sim)
    common['inflation_layer']['inflation_radius'] = max(common['robot_radius'], inflation)
    local = dict(common, global_frame='odom', width=5, height=5)
    world = dict(common, global_frame='odom', width=16, height=16, track_unknown_space=True)
    if mode in ('prior', 'slam'):
        # 局部窗口和 odom 仍使用标准障碍层。只在有底图的全局规划中修正历史占用。
        obstacles = dict(common['obstacle_layer'], plugin='navigation::ObservedLayer')
        world.update(global_frame='map', rolling_window=False,
                     obstacle_layer=obstacles,
                     plugins=['static_layer'] + common['plugins'],
                     static_layer={'plugin': 'nav2_costmap_2d::StaticLayer',
                                   'map_subscribe_transient_local': True, 'map_topic': '/map'})
    speed = cfg['max_speed']
    nav['controller_server']['FollowPath'].update(
        vx_max=speed, vx_min=-speed, vy_max=speed, wz_max=cfg['max_yaw_rate'])
    result = {name: {'ros__parameters': dict(values, use_sim_time=sim)}
              for name, values in nav.items()}
    for name, values in [('local_costmap', local), ('global_costmap', world)]:
        result[name] = {name: {'ros__parameters': values}}
    # 展开 YAML 别名以兼容 Humble 的参数解析器。

    class Dumper(yaml.SafeDumper):
        def ignore_aliases(self, data):
            return True
    path = Path(launch_config.log_dir) / 'nav2.yaml'
    path.write_text(yaml.dump(result, Dumper=Dumper, sort_keys=False))
    return str(path)


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode, source, port = arg('mode'), arg('input'), arg('port')
    sim = arg('use_sim_time') == 'true'
    cfg_file = Path(arg('vehicle')).expanduser().resolve()
    cfg = yaml.safe_load(cfg_file.read_text())
    calibrated = cfg.get('calibrated') is True
    # 旧的本机配置沿用原有上限，避免更新软件后意外提速。
    cfg.setdefault('keyboard_max_speed', cfg['max_speed'])
    cfg.setdefault('keyboard_max_yaw_rate', cfg['max_yaw_rate'])
    for key in ('base_height', 'half_length', 'half_width', 'min_height', 'max_height',
                'keyboard_max_speed', 'keyboard_max_yaw_rate',
                'max_speed', 'max_yaw_rate', 'corner_speed'):
        cfg[key] = float(cfg[key])
        if not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f'车辆参数 {key} 应为正数')
    if not (cfg['min_height'] < cfg['max_height'] and cfg['corner_speed'] <= cfg['max_speed']):
        raise ValueError('检查障碍物高度和弯道速度')
    if port and (sim or source != 'live'):
        raise ValueError('串口输出要求 input:=live 和真实时钟，回放请留空 port')
    if port and not calibrated:
        raise ValueError(f'车辆尚未确认标定，USB 未开启。请核对 {cfg_file}，仅调试感知或键盘时请省略 port')
    if mode == 'mapping' and arg('route'):
        raise ValueError('mapping 模式仅支持手推或键盘建图，自动路线请使用 slam 模式')
    site = Path(arg('site')).expanduser().resolve()
    if mode == 'prior' and not all((site / name).is_file() for name in
                                   ['map.yaml', 'map.pgm', 'global_map.pcd']):
        raise ValueError(f'缺少先验地图文件，请核对 {site}')
    if mode in ('slam', 'mapping') and site.exists():
        raise ValueError(f'{site} 已存在，请指定一个新地图目录，以免覆盖原图')
    route = str(Path(arg('route')).expanduser().resolve()) if arg('route') else ''
    if route and not Path(route).is_file():
        raise ValueError(f'找不到路线 {route}')

    actions = [LogInfo(msg=f'模式 {mode}，输入 {source}，USB {port or "关闭"}'),
               LogInfo(msg=f'车辆配置 {cfg_file}')]
    if not calibrated:
        actions.append(LogInfo(msg='车辆尚未确认标定。建图前请核对安装高度、角度和车体尺寸。'))

    def node(pkg, exe, params=None, files=(), **kwargs):
        actions.append(Node(package=pkg, executable=exe, output='screen',
                            parameters=[*files, dict(params or {}, use_sim_time=sim)], **kwargs))

    xyz, rpy, offset = (np.array(cfg[k], dtype=float) for k in
                        ['lidar_xyz', 'lidar_rpy', 'lidar_in_imu'])
    if not all(v.shape == (3, ) and np.isfinite(v).all() for v in (xyz, rpy, offset)):
        raise ValueError('雷达安装外参必须是三个有限数值')
    rot = rotation(rpy)
    imu_xyz = xyz - rot @ offset
    for frame, position in [('mid360_frame', xyz), ('imu_link', imu_xyz)]:
        args = ['--frame-id', 'base_link', '--child-frame-id', frame]
        for key, v in zip(['x', 'y', 'z', 'roll', 'pitch', 'yaw'], [*position, *rpy]):
            args += ['--' + key, str(v)]
        node('tf2_ros', 'static_transform_publisher', name='tf_' + frame, arguments=args)

    if source == 'live':
        lidar_file = Path(arg('lidar')).expanduser().resolve()
        if not lidar_file.is_file():
            raise ValueError(f'找不到雷达配置 {lidar_file}')
        actions.append(LogInfo(msg=f'雷达配置 {lidar_file}'))
        node('livox_ros_driver2', 'livox_ros_driver2_node',
             {'xfer_format': 1, 'multi_topic': 0, 'data_src': 0, 'publish_freq': 10.0,
              'output_data_type': 0, 'frame_id': 'mid360_frame',
              'user_config_path': str(lidar_file)},
             name='livox_lidar_publisher')
    if source in ('live', 'raw'):
        node('sensors', 'mid360_adapter')
    if source != 'processed':
        node('dalio', 'odometry',
             {'mapping.base_to_imu_T': imu_xyz.tolist(),
              'mapping.base_to_imu_R': rot.ravel().tolist(),
              'mapping.extrinsic_T': offset.tolist(),
              'mapping.extrinsic_R': np.eye(3).ravel().tolist()},
             [share('dalio', 'config/mid360.yaml')])
    shape = {k: cfg[k] for k in ['half_length', 'half_width', 'min_height', 'max_height']}
    if mode in ('mapping', 'slam'):
        grid = dict(shape, base_height=cfg['base_height'], lidar_x=float(xyz[0]),
                    lidar_y=float(xyz[1]), lidar_z=float(xyz[2]))
        node('mapping', 'mapping',
             {'output': str(site), 'sensors_file': str(cfg_file), 'grid': grid},
             [share('mapping', 'config/mapping.yaml')], sigterm_timeout='30')
    if mode == 'prior':
        pose = dict(zip(['x', 'y', 'z', 'yaw'], map(float, cfg['initial_pose'])))
        node('localization', 'localizer',
             {'map_file': str(site / 'global_map.pcd'), 'initial_pose': pose,
              'publish_prior': arg('rviz') == 'true'},
             [share('localization', 'config/localization.yaml')])

    node('cloud_filter', 'cloud_filter', dict(shape, base_height=cfg['base_height']),
         [share('cloud_filter', 'config/filter.yaml')])
    if mode != 'mapping':
        params = nav_params(mode, cfg, sim)
        managed = ['planner_server', 'controller_server']
        if mode == 'prior':
            node('nav2_map_server', 'map_server', {'yaml_filename': str(site / 'map.yaml')})
            managed.insert(0, 'map_server')
        node('nav2_planner', 'planner_server', files=[params])
        node('nav2_controller', 'controller_server', files=[params],
             remappings=[('cmd_vel', '/nav/velocity')])
        node('nav2_lifecycle_manager', 'lifecycle_manager',
             {'autostart': True, 'node_names': managed}, name='navigation_lifecycle')
    limits = {k: cfg[k] for k in ('max_speed', 'max_yaw_rate')}
    keyboard = {'keyboard_' + k: cfg['keyboard_' + k] for k in limits}
    if port:
        # mission 分别限速，USB 桥取两种模式的共同上限。
        bridge = {k: max(limits[k], keyboard['keyboard_' + k]) for k in limits}
        node('usb_bridge', 'usb_bridge', dict(bridge, port=port))
    node('mission', 'mission', dict(limits, **keyboard, mode=mode, route=route, hardware=bool(port),
         corner_speed=cfg['corner_speed'], run_dir=str(Path(arg('runs')).resolve())))
    if arg('rviz') == 'true':
        node('rviz2', 'rviz2', arguments=['-d', share('bringup', 'rviz/navigation.rviz'),
                                          '-f', 'odom' if mode == 'odom' else 'map'])
    return actions


def generate_launch_description():
    root = Path(os.environ.get('NAV_WS', os.getcwd()))

    def default_config(package, name):
        local = root / '.local' / name
        return str(local) if local.is_file() else share(package, 'config/' + name)

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping',
                              choices=['mapping', 'prior', 'odom', 'slam']),
        DeclareLaunchArgument('input', default_value='live',
                              choices=['live', 'raw', 'sensors', 'processed']),
        DeclareLaunchArgument('port', default_value='', description='留空时不打开任何串口'),
        DeclareLaunchArgument('route', default_value=''),
        DeclareLaunchArgument('site', default_value=str(root/'maps/site_01')),
        DeclareLaunchArgument('runs', default_value=str(root/'output/runs')),
        DeclareLaunchArgument('vehicle', default_value=default_config('bringup', 'vehicle.yaml')),
        DeclareLaunchArgument('lidar', default_value=default_config('sensors', 'mid360.json')),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
