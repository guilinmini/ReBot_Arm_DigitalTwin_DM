from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_share = FindPackageShare("rebotarm_bringup")
    arm_namespace = LaunchConfiguration("arm_namespace")
    joint_state_rate = LaunchConfiguration("joint_state_rate")
    max_joint_speed = LaunchConfiguration("max_joint_speed")
    use_rviz = LaunchConfiguration("use_rviz")
    robot_joint_state_topic = LaunchConfiguration("robot_joint_state_topic")
    rviz_config = LaunchConfiguration("rviz_config")

    urdf_file = PathJoinSubstitution(
        [bringup_share, "description", "urdf", "ReBot_Arm_DM.urdf"]
    )
    rviz_urdf_compat = PathJoinSubstitution(
        [bringup_share, "launch", "rviz_urdf_compat.py"]
    )
    robot_description = ParameterValue(
        Command(["python3 ", rviz_urdf_compat, " ", urdf_file]), value_type=str
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_fake_driver", default_value="true"),
            DeclareLaunchArgument("arm_namespace", default_value="rebotarm"),
            DeclareLaunchArgument("joint_state_rate", default_value="100.0"),
            DeclareLaunchArgument("max_joint_speed", default_value="1.8"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument(
                "robot_joint_state_topic",
                default_value=["/", arm_namespace, "/joint_states"],
                description="Joint feedback used to publish the robot TF tree.",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution([bringup_share, "rviz", "rebotarm.rviz"]),
            ),
            Node(
                package="rebotarmcontroller",
                executable="FakeReBotArmDriver",
                condition=IfCondition(LaunchConfiguration("use_fake_driver")),
                name="fake_rebotarm_driver",
                output="screen",
                parameters=[
                    {
                        "arm_namespace": arm_namespace,
                        "joint_state_rate": joint_state_rate,
                        "max_joint_speed": max_joint_speed,
                    }
                ],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
                remappings=[("/joint_states", robot_joint_state_topic)],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
                condition=IfCondition(use_rviz),
            ),
        ]
    )
