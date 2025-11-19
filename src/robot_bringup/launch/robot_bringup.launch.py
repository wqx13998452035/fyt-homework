from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # 定位参数文件路径
    sensor_params = PathJoinSubstitution(
        [FindPackageShare("robot_bringup"), "config", "robot_sensors.yaml"]  
    )
    tracker_params = PathJoinSubstitution(
        [FindPackageShare("robot_bringup"), "config", "robot_tracker.yaml"]
    )
    controller_params = PathJoinSubstitution(
        [FindPackageShare("robot_bringup"), "config", "robot_controller.yaml"]
    )

    #
    nodes = [
        # 1. 传感器节点
        Node(
            package="robot_sensors",  
            executable="sensors_node",  # 可执行文件名不变（根据实际编译结果填写）
            name="sensors_node",
            parameters=[sensor_params],      # 加载传感器参数文件
            output="screen"
        ),
        # 2. 跟踪节点
        Node(
            package="robot_tracker",
            executable="robot_tracker_node",
            name="robot_tracker_node",
            parameters=[tracker_params],
            output="screen"
        ),
        # 3. 解算节点（无参数）
        Node(
            package="robot_solver",
            executable="robot_solver_node",
            name="robot_solver_node",
            output="screen"
        ),
        # 4. 控制节点
        Node(
            package="robot_controller",
            executable="robot_controller_node",
            name="robot_controller_node",
            parameters=[controller_params],
            output="screen"
        )
    ]
    return LaunchDescription(nodes)