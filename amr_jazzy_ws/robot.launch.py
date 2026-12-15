from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent
PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'


def share(pkg, path):
    return str(Path(get_package_share_directory(pkg)) / path)


def mount(frame, pose):
    args = ['--frame-id', 'base_link', '--child-frame-id', frame]
    for field, value in zip(('x','y','z','roll','pitch','yaw'), pose):
        args.extend(['--'+field, str(value)])
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name=frame+'_mount', arguments=args)


def stack(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    nav = str(ROOT/'nav.yaml')
    nodes = [
        Node(package='amr_serial', executable='bridge', parameters=[str(ROOT/'gyro.yaml')],
             remappings=[('odom','wheel/odom'), ('cmd_vel',arg('motor_topic'))]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(ROOT/'ekf.yaml')], remappings=[('odometry/filtered','odom')]),
        Node(package='rplidar_ros', executable='rplidar_composition', parameters=[{
            'serial_port': PORT, 'serial_baudrate': 115200, 'frame_id': 'laser_link',
            'angle_compensate': True, 'inverted': False}]),
        # Floor origin halfway between axles. IMU alignment remains provisional.
        mount('imu_link', [0,0,0,0,0,0]),
        mount('laser_link', [float(arg('laser_'+k)) for k in ('x','y','z','roll','pitch','yaw')]),
    ]
    if arg('mode') == 'mapping':
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            share('slam_toolbox','launch/online_async_launch.py')), launch_arguments={
                'use_sim_time':'false', 'slam_params_file':str(ROOT/'slam.yaml')}.items()))
    else:
        path = Path(arg('map')).expanduser().resolve()
        if not path.is_file():
            raise ValueError('Pass map:=/absolute/path/to/saved.yaml')
        bt = share('nav2_bt_navigator','behavior_trees/navigate_w_replanning_time.xml')
        servers = [('nav2_map_server','map_server',{'yaml_filename':str(path)}),
                   ('nav2_amcl','amcl',{}), ('nav2_controller','controller_server',{}),
                   ('nav2_planner','planner_server',{}),
                   ('nav2_bt_navigator','bt_navigator',{'default_nav_to_pose_bt_xml':bt})]
        for pkg, name, extra in servers:
            nodes.append(Node(package=pkg, executable=name, name=name, parameters=[nav, extra]))
        nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
                          name='navigation_manager',parameters=[{'autostart':True,
                          'node_names':[name for _,name,_ in servers]}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode',default_value='mapping',choices=['mapping','navigation']),
        DeclareLaunchArgument('map',default_value=''),
        DeclareLaunchArgument('motor_topic',default_value='/cmd_vel'),
        *[DeclareLaunchArgument('laser_'+key,default_value={'x':'0.1225','z':'0.245'}.get(key,'0.0'))
          for key in ('x','y','z','roll','pitch','yaw')],
        OpaqueFunction(function=stack)])
