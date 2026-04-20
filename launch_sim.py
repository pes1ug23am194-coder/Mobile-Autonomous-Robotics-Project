"""
launch_sim.py — ROS2 launch file
Starts: Gazebo + robot_state_publisher + joint_state_broadcaster + ball_detector node
"""
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution, Command
import os

URDF_PATH = os.path.join(
    os.path.dirname(__file__), "arm_6dof.urdf"
)

def generate_launch_description():
    # Robot state publisher (broadcasts TF from URDF)
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{
            "robot_description": open(URDF_PATH).read(),
            "use_sim_time": True,
        }],
    )

    # Gazebo Sim (Jazzy uses Gazebo Sim, formerly Ignition)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py"
            ])
        ]),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    # Spawn robot in Gazebo Sim
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-name", "arm_6dof", "-file", URDF_PATH,
                   "-x", "0", "-y", "0", "-z", "0.05"],
        output="screen",
    )

    # Bridge for Camera (Gazebo Sim topic -> ROS 2 topic)
    # Jazzy uses image_bridge for more efficient image transport
    bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/camera/image_raw"],
        output="screen",
    )

    # Bridge for Camera Info and other metadata
    info_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        output="screen",
    )

    # Joint state broadcaster
    jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # Position controller
    pos_ctrl = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--controller-manager", "/controller_manager"],
    )

    # Ball detector node (run directly as python node for simplicity)
    detector_node = Node(
        executable="python3",
        arguments=[os.path.join(os.path.dirname(__file__), "ball_detector_node.py")],
        name="ball_detector",
        parameters=[{
            "target_color": "both",
            "arm_enabled": True,
        }],
        output="screen",
    )

    return LaunchDescription([
        gazebo,
        robot_state_pub,
        bridge,
        info_bridge,
        TimerAction(period=2.0, actions=[spawn_robot]),
        TimerAction(period=4.0, actions=[jsb]),
        TimerAction(period=5.0, actions=[pos_ctrl]),
        TimerAction(period=3.0, actions=[detector_node]),
    ])
