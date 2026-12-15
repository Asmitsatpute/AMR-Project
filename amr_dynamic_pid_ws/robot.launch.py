"""Dynamic Nav2. External sensors by default; no USB devices in simulation."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent
PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'


def mount(frame, x, z):
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name=frame+'_mount', arguments=['--frame-id', 'base_link',
                '--child-frame-id', frame, '--x', str(x), '--z', str(z)])


def stack(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    offline_speed = arg('offline_speed')
    if offline_speed and (arg('hardware') != 'false' or arg('drive_enabled') != 'false'):
        raise ValueError('Speed previews require hardware and drive_enabled both false')
    path = Path(arg('map')).expanduser().resolve()
    if not path.is_file():
        raise ValueError('Missing occupancy map: '+str(path))
    nodes = [mount('imu_link', 0, 0), mount('laser_link', 0.1225, 0.245)]
    if arg('hardware') == 'true':
        nodes.extend([
            Node(package='amr_serial', executable='bridge', parameters=[str(ROOT/'gyro.yaml'),
                     {'drive_enabled': arg('drive_enabled') == 'true'}],
                 remappings=[('odom','wheel/odom'), ('cmd_vel',arg('motor_topic'))]),
            Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                 parameters=[str(ROOT/'ekf.yaml')], remappings=[('odometry/filtered','odom')]),
            Node(package='rplidar_ros', executable='rplidar_composition', parameters=[{
                'serial_port': PORT, 'serial_baudrate': 115200, 'frame_id': 'laser_link',
                'angle_compensate': True, 'inverted': False}])])
    servers = [('nav2_map_server','map_server',{'yaml_filename':str(path)}),
               ('nav2_amcl','amcl',{}), ('nav2_controller','controller_server',{}),
               ('nav2_planner','planner_server',{}), ('nav2_behaviors','behavior_server',{}),
               ('nav2_bt_navigator','bt_navigator',
                {'default_nav_to_pose_bt_xml':str(ROOT/'dynamic.xml')})]
    for pkg, name, extra in servers:
        if offline_speed and name == 'controller_server':
            extra.update({'FollowPath.max_vel_x': float(offline_speed),
                          'FollowPath.max_speed_xy': float(offline_speed)})
        nodes.append(Node(package=pkg, executable=name, name=name,
                          remappings=[('/cmd_vel', '/speed_preview/cmd_vel')] if offline_speed else [],
                          parameters=[str(ROOT/'nav.yaml'), extra]))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
                      name='dynamic_manager',parameters=[{'autostart':True,
                      'node_names':[name for _,name,_ in servers]}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map',default_value=str(ROOT/'maps/room2.yaml')),
        DeclareLaunchArgument('hardware',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('offline_speed', default_value='', choices=['','0.12','0.15'],
                              description='Hardware-disabled DWB linear speed cap in m/s'),
        DeclareLaunchArgument('drive_enabled',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('motor_topic',default_value='/disconnected_motor_input'),
        OpaqueFunction(function=stack)])
