"""Isolated headless regression checks with actual MuJoCo dynamics."""
import json

import mujoco
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from rebotarm_mujoco.bench_scenes import Scene
from rebotarm_mujoco.mujoco_physics_grasp import MujocoPhysicsGrasp
from rebotarm_mujoco.real2sim_sync import MujocoReal2Sim


def load(scene):
    path = MujocoReal2Sim._package_root() / "models/rebotarm_b601_colored.xml"
    return MujocoReal2Sim._load_mujoco_model(path, scene)


def test_independent_models_and_seed():
    calibration = load(Scene("calibration"))
    assert calibration.nq == 8
    assert calibration.geom("checker_9_6").contype[0] == 0
    original = load(Scene())
    assert original.nq == 29
    assert np.isclose(original.body("red_cube").mass[0], .04)
    g = load(Scene("g", 17, True, 65, .7))
    assert g.camera("bench_side").id >= 0
    assert np.isclose(g.body("red_cube").mass[0], .065)
    assert np.isclose(g.geom_friction[g.body("red_cube").geomadr[0], 0], .7)
    assert np.allclose(load(Scene("g", 17, True)).qpos0[:3], g.qpos0[:3])
    assert not np.allclose(load(Scene("g", 18, True)).qpos0[:3], g.qpos0[:3])
    assert np.all(np.abs(g.qpos0[:2] - [.24, -.08]) <= .03)
    with pytest.raises(ValueError):
        Scene("t2", randomize=True)


@pytest.mark.parametrize("scene,item", [
    ("s0", "blue_block"), ("s0", "red_cube"), ("s0", "yellow_cylinder"),
    ("g", "red_cube"), ("s1", "red_cube"), ("t1", "egg"), ("t1", "cup"), ("t2", "cup"),
])
def test_external_control(scene, item, monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "98")
    args = ["--ros-args", "-p", "scene:="+scene, "-p", "item:="+item,
            "-p", "open_viewer:=false", "-p", f"record_dir:={tmp_path}"]
    if scene in ("g", "s0"):
        args.extend(["-p", "randomize:=true", "-p", "seed:=42"])
    rclpy.init(args=args)
    try:
        node = MujocoPhysicsGrasp()
        try:
            exercise(node)
        finally:
            node.close()
            node.destroy_node()
    finally:
        rclpy.shutdown()
    rows = [json.loads(line) for line in next(tmp_path.glob("*.jsonl")).read_text().splitlines()]
    assert rows[0]["source"] == "sim"
    assert rows[0]["trial_id"] == 0 and rows[-1]["trial_id"] == 1
    assert rows[0]["item"] == item
    assert all("goal_xyz_m" in obj for obj in rows[0]["objects"])
    assert np.allclose(rows[-1]["target"], 0.)


def exercise(node):
    trial = node.trial
    assert node.target_topic == "/rebotarm/mujoco/joint_targets"
    assert node.model.neq == 0
    assert node.model.jnt_type[node.model.body_jntadr[trial.body]] == mujoco.mjtJoint.mjJNT_FREE
    initial = node.data.qpos.copy()
    for _ in range(100):
        node._control_timer()
    assert np.allclose(node._target_q, 0.)
    assert trial.force[2] > 0 and max(trial.force[:2]) == 0
    assert trial.max_lift < .001
    if node.scene.name == "t2":
        assert trial.snapshot()["hand_x_m"] > .505
        assert trial.min_clearance > 0
    if node.scene.name == "t1":
        assert not trial.snapshot()["break_proxy"]
        trial.peak[0] = trial.threshold + .1
        assert trial.snapshot()["break_proxy"]

    cmd = JointState(name=["finger_left", "joint1"], position=[.03, .1])
    cmd.header.stamp = node.get_clock().now().to_msg()
    node._target_callback(cmd)
    for _ in range(450):
        node._control_timer()
    assert abs(node.data.joint("joint1").qpos[0] - .1) < .003
    assert abs(node.data.joint("finger_left").qpos[0] - .03) < .001
    assert abs(node.data.joint("finger_right").qpos[0] + .03) < .001
    node._target_callback(JointState(name=["finger_left"], position=[.01], velocity=[-.01]))
    assert np.allclose(node._target_qd[-2:], [-.01, .01])
    node._target_callback(JointState(name=["finger_left"], position=[.06]))
    assert np.allclose(node._target_qd, 0.)
    assert np.allclose(node._target_q[-2:], [.05, -.05])
    assert node._target_q[0] == .1

    previous = node._target_q.copy()
    for names, positions in [
        (["joint1", "joint1"], [0., .2]),
        (["joint1", "joint2"], [.2, float("nan")]),
        (["joint1", "unknown"], [.2, 0.]),
        (["joint1", "joint2"], [.2]),
    ]:
        node._target_callback(JointState(name=names, position=positions))
        assert np.array_equal(node._target_q, previous)
    node._publish_timer()
    assert node._reset_scene(Trigger.Request(), Trigger.Response()).success
    node._target_callback(cmd)  # queued before reset
    assert np.allclose(node.data.qpos, initial)
    assert np.allclose(node._target_q, 0.)
    assert trial.max_lift == 0 and not trial.peak.any()
    node._publish_timer()
