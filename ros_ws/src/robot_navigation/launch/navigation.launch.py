import os 
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    robot_package_path = get_package_share_directory('robot')
    navigation_package_path = get_package_share_directory('robot_navigation')

    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                robot_package_path,
                'launch',
                'simulation.launch.py'
            )
        )
    )

    map_yaml_path = os.path.join(
        navigation_package_path,
        'maps',
        'competition_map.yaml'
    )

    map_server_node = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",

        parameters=[
            {
                "yaml_filename": map_yaml_path,
                "use_sim_time": True
            }
        ]
    )

    nav2_params_path = os.path.join(
        navigation_package_path,
        "config",
        "nav2_params.yaml"
    )

    planner_server_node = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",

        parameters=[
            nav2_params_path,
            {
                "use_sim_time": True
            }
        ]
    )

    controller_server_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",

        parameters=[
            nav2_params_path,
            {
                "use_sim_time": True
            }
        ]
    )

    map_to_odom_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom_publisher",
        output="screen",

        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",

            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",

            "--frame-id", "map",
            "--child-frame-id", "odom"
        ]
    )

    bt_xml_path = os.path.join(
        navigation_package_path,
        "behavior_trees",
        "navigate_to_pose.xml"
    )

    # --------------------------------------------------
    # BT Navigator
    # 负责按照行为树组织规划与控制
    # --------------------------------------------------
    bt_navigator_node = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",

        parameters=[
            nav2_params_path,
            {
                "use_sim_time": True,
                "default_nav_to_pose_bt_xml": bt_xml_path
            }
        ]
    )

    lifecycle_manager_node = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",

        parameters=[
            {
                "use_sim_time": True,

                # 启动后自动执行 configure 和 activate
                "autostart": True,

                # 需要管理哪些生命周期节点
                "node_names": ["map_server",
                                "planner_server",
                                "controller_server",
                                "bt_navigator"
                                ]
            }
        ]
    )

    delayed_nav2_nodes = TimerAction(
        period=8.0,
        actions=[
            map_server_node,
            map_to_odom_node,
            planner_server_node,
            controller_server_node,
            bt_navigator_node
        ]
    )

    delayed_lifecycle_manager = TimerAction(
        period=10.0,
        actions=[lifecycle_manager_node]
    )

    return LaunchDescription(
        [
            simulation_launch,
            delayed_nav2_nodes,
            delayed_lifecycle_manager
        ]
    )