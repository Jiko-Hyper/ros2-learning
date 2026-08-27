import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    OpaqueFunction,
    RegisterEventHandler
)
from launch.launch_description_sources import PythonLaunchDescriptionSource

import subprocess
import time

from launch.event_handlers import OnShutdown

def cleanup_gazebo(context):
    """
    清理上一次异常残留的 Gazebo Sim server。
    正常情况下 TERM 就会退出；
    如果还没有退出，再使用 KILL 兜底。
    """

    subprocess.run(
        ['pkill', '-TERM', '-f', 'gz-sim-main.*compitition.sdf'],
        check=False
    )

    time.sleep(0.5)

    subprocess.run(
        ['pkill', '-KILL', '-f', 'gz-sim-main.*compitition.sdf'],
        check=False
    )

    return []

def generate_launch_description():

    cleanup_before_start = OpaqueFunction(
    function=cleanup_gazebo
    )

    cleanup_on_shutdown = RegisterEventHandler(
    OnShutdown(
        on_shutdown=[
            OpaqueFunction(function=cleanup_gazebo)
        ]
        )
    )
    # ===============================
    # 1. 获取 package 路径
    # ===============================
    robot_pkg = get_package_share_directory('robot')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')


    # ===============================
    # 2. 启动你原来的 robot.launch.py
    # ===============================
    #相当于以前手动 ros2 launch robot robot.launch.py
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                robot_pkg,
                'launch',
                'robot.launch.py'
            )
        )
    )


    # ===============================
    # 3. 启动 Gazebo
    # ===============================
    #相当于：ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r empty.sdf"
    # -r 表示 Gazebo 打开后直接运行仿真
    world_file = os.path.join(
        robot_pkg, 
        'worlds',
        'compitition.sdf'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_pkg,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'-r {world_file}'
        }.items()
    )

    # ===============================
    # 4. 把机器人生成到 Gazebo
    # ===============================
    #执行 ros2 run ros_gz_sim create \
    #    -name robot \
    #   -topic /robot_description
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',

        arguments=[
            '-name', 'robot',
            '-topic', '/robot_description',
            '-x', '0',
            '-y', '0',
            '-z', '0.1'
        ],

        output='screen'
    )



    delayed_spawn_robot = TimerAction(
        period=5.0,
        actions=[
            spawn_robot
        ]
    )
    
    # ===============================
    # 5. 建立雷达数据联系
    # ===============================
    lidar_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',

        arguments=[
            # Gazebo -> ROS2
            '/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # Gazebo -> ROS2
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # ROS2 -> Gazebo
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],

        output='screen'
    )

    # ===============================
    # 6. 一次启动全部
    # ===============================
    return LaunchDescription([
        cleanup_before_start,
        cleanup_on_shutdown,

        robot_launch,
        gazebo,
        delayed_spawn_robot,
        lidar_node
    ])