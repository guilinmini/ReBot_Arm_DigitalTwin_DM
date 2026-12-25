"""Start the MuJoCo desktop simulation, joint controls, camera, and RViz."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from rebotarm_mujoco.bench_scenes import PHYSICS_STATES, Scene, SCENES


def _include(package, filename, arguments, *, condition=None):
    # Child launches reuse names such as joint_state_topic and publish_hz.
    # Keep their configurations (and the camera's EGL environment) local.
    return GroupAction(
        condition=condition,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare(package), "launch", filename])
                ),
                launch_arguments=arguments.items(),
            )
        ],
    )


def _validate(context):
    args = context.launch_configurations
    scene = Scene(args["scene"], int(args["seed"]), args["randomize"] == "true",
                  float(args["mass_g"]), float(args["friction"]))
    if args["record_dir"] and not scene.objects:
        raise ValueError("record_dir requires s0, g, s1, t1 or t2")
    if args["camera_name"] == "bench_side" and args["use_color_detector"].lower() == "true":
        raise ValueError("The colour detector requires overhead_rgb")
    if args["camera_name"] == "bench_side" and scene.name == "default":
        raise ValueError("bench_side requires a bench scene")
    if args["item"] != "auto" and args["item"] not in scene.objects:
        raise ValueError(f"Expected item:=auto or one of {scene.objects}")

    legacy = scene.name == "default"
    gui = args["use_joint_gui"]
    if gui == "auto":
        gui = "true" if legacy else "false"
    return [
        SetLaunchConfiguration("use_fake_driver", "true" if legacy else "false"),
        SetLaunchConfiguration("slider_mode", "commands" if legacy else "simulation"),
        SetLaunchConfiguration("show_sliders", gui),
    ]


def generate_launch_description():
    mujoco_share = FindPackageShare("rebotarm_mujoco")
    model_path = LaunchConfiguration("model_path")
    joint_map_file = LaunchConfiguration("joint_map_file")
    physics_joint_states = PHYSICS_STATES
    object_states = "/rebotarm/mujoco/object_states"

    return LaunchDescription(
        [
            DeclareLaunchArgument("scene", default_value="default", choices=list(SCENES)),
            DeclareLaunchArgument("item", default_value="auto", description="Object to monitor."),
            DeclareLaunchArgument("randomize", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("seed", default_value="0"),
            DeclareLaunchArgument("mass_g", default_value="50.0", description="G/S1 cube mass in grams."),
            DeclareLaunchArgument("friction", default_value="1.5", description="G/S1 sliding friction."),
            DeclareLaunchArgument("break_force_n", default_value="10.0", description="T1 proxy threshold."),
            DeclareLaunchArgument("record_dir", default_value="", description="Optional JSONL directory."),
            DeclareLaunchArgument("camera_name", default_value="overhead_rgb",
                                  description="Use overhead_rgb or bench_side in bench scenes."),
            DeclareLaunchArgument(
                "use_rviz", default_value="true", description="Open RViz with robot and RGB views."
            ),
            DeclareLaunchArgument(
                "use_joint_gui", default_value="auto", choices=["auto", "true", "false"],
                description="Open sliders. By default only the original scene opens them."
            ),
            DeclareLaunchArgument(
                "open_viewer", default_value="true", description="Open the MuJoCo viewer."
            ),
            DeclareLaunchArgument(
                "use_camera", default_value="true", description="Publish the overhead RGB camera."
            ),
            DeclareLaunchArgument(
                "use_color_detector",
                default_value="false",
                description="Optionally detect colored objects; disabled for raw camera output.",
            ),
            DeclareLaunchArgument(
                "model_path",
                default_value=PathJoinSubstitution(
                    [mujoco_share, "models", "rebotarm_b601_colored.xml"]
                ),
            ),
            DeclareLaunchArgument(
                "joint_map_file",
                default_value=PathJoinSubstitution(
                    [mujoco_share, "config", "joint_map_kinematic.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [mujoco_share, "rviz", "simulation.rviz"]
                ),
            ),
            OpaqueFunction(function=_validate),
            _include(
                "rebotarm_bringup",
                "fake_bringup.launch.py",
                {
                    "use_rviz": LaunchConfiguration("use_rviz"),
                    "rviz_config": LaunchConfiguration("rviz_config"),
                    "robot_joint_state_topic": physics_joint_states,
                },
            ),
            _include(
                "rebotarm_mujoco",
                "mujoco_physics_grasp.launch.py",
                {
                    "model_path": model_path,
                    "joint_map_file": joint_map_file,
                    "sim_joint_state_topic": physics_joint_states,
                    "object_states_topic": object_states,
                    "open_viewer": LaunchConfiguration("open_viewer"),
                },
            ),
            _include(
                "rebotarm_mujoco",
                "sim_task_server.launch.py",
                {
                    "model_path": model_path,
                    "joint_map_file": joint_map_file,
                },
            ),
            GroupAction(
                condition=IfCondition(LaunchConfiguration("use_camera")),
                actions=[
                    _include(
                        "rebotarm_mujoco",
                        "sim_rgb_camera.launch.py",
                        {
                            "model_path": model_path,
                            "joint_map_file": joint_map_file,
                            "joint_state_topic": physics_joint_states,
                            "object_states_topic": object_states,
                            "camera_name": LaunchConfiguration("camera_name"),
                            "frame_id": [LaunchConfiguration("camera_name"), "_frame"],
                            "virtual_grasp_enabled": "false",
                            "render_target_marker": "false",
                        },
                    ),
                    _include(
                        "rebotarm_mujoco",
                        "sim_color_detector.launch.py",
                        {},
                        condition=IfCondition(LaunchConfiguration("use_color_detector")),
                    ),
                ],
            ),
            _include(
                "rebotarm_mujoco",
                "joint_slider_gui.launch.py",
                {"publish_mode": LaunchConfiguration("slider_mode")},
                condition=IfCondition(LaunchConfiguration("show_sliders")),
            ),
        ]
    )
