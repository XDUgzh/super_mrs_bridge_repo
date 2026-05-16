import importlib.util
import math
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock
from importlib.machinery import SourceFileLoader

import pytest


def install_ros_stubs(monkeypatch):
    rospy = SimpleNamespace(
        Time=SimpleNamespace(now=lambda: "stamp"),
        Duration=lambda secs=0.0: secs,
        get_param=lambda name, default=None: default,
        Publisher=lambda *args, **kwargs: SimpleNamespace(publish=lambda msg: None),
        Subscriber=lambda *args, **kwargs: None,
        loginfo=lambda *args, **kwargs: None,
        logwarn=lambda *args, **kwargs: None,
        logwarn_throttle=lambda *args, **kwargs: None,
        loginfo_throttle=lambda *args, **kwargs: None,
        Rate=lambda hz: SimpleNamespace(sleep=lambda: None),
        is_shutdown=lambda: True,
        wait_for_service=lambda *args, **kwargs: None,
        ServiceProxy=lambda *args, **kwargs: MagicMock(),
        ROSException=Exception,
        ServiceException=Exception,
        init_node=lambda *args, **kwargs: None,
    )
    monkeypatch.setitem(__import__("sys").modules, "rospy", rospy)
    monkeypatch.setitem(
        __import__("sys").modules,
        "rosservice",
        SimpleNamespace(get_service_type=lambda name: "mrs_msgs/ReferenceStampedSrv"),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "geometry_msgs.msg",
        SimpleNamespace(
            Point=lambda x=0.0, y=0.0, z=0.0: SimpleNamespace(x=x, y=y, z=z),
            PoseStamped=lambda: SimpleNamespace(
                header=SimpleNamespace(stamp=None, frame_id=""),
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                ),
            ),
        ),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "gazebo_msgs.msg",
        SimpleNamespace(ModelStates=object),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "mrs_msgs.msg",
        SimpleNamespace(
            Reference=lambda: SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                heading=0.0,
            )
        ),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "mrs_msgs.srv",
        SimpleNamespace(
            ReferenceStampedSrv=object,
            ReferenceStampedSrvRequest=lambda: SimpleNamespace(
                header=SimpleNamespace(stamp=None, frame_id=""),
                reference=None,
            ),
        ),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "nav_msgs.msg",
        SimpleNamespace(Odometry=object),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "sensor_msgs.msg",
        SimpleNamespace(PointCloud2=object),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "sensor_msgs.point_cloud2",
        SimpleNamespace(read_points=lambda msg, field_names=None, skip_nans=True: msg.points),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "std_srvs.srv",
        SimpleNamespace(Trigger=object),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "std_msgs.msg",
        SimpleNamespace(Bool=lambda data=False: SimpleNamespace(data=data)),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "tf2_ros",
        SimpleNamespace(
            Buffer=lambda *args, **kwargs: SimpleNamespace(
                lookup_transform=lambda *args, **kwargs: SimpleNamespace(
                    transform=SimpleNamespace(
                        translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                        rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                    )
                )
            ),
            TransformListener=lambda *args, **kwargs: None,
            LookupException=Exception,
            ConnectivityException=Exception,
            ExtrapolationException=Exception,
        ),
    )
    monkeypatch.setitem(
        __import__("sys").modules,
        "quadrotor_msgs.msg",
        SimpleNamespace(PositionCommand=object),
    )


@pytest.fixture()
def bridge_module(monkeypatch):
    install_ros_stubs(monkeypatch)
    path = Path(__file__).resolve().parents[1] / "scripts" / "super_mrs_bridge_node"
    loader = SourceFileLoader("super_mrs_bridge_node", str(path))
    spec = importlib.util.spec_from_loader("super_mrs_bridge_node", loader)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture()
def mission_module(monkeypatch):
    install_ros_stubs(monkeypatch)
    path = Path(__file__).resolve().parents[1] / "scripts" / "super_mrs_mission_manager_node"
    loader = SourceFileLoader("super_mrs_mission_manager_node", str(path))
    spec = importlib.util.spec_from_loader("super_mrs_mission_manager_node", loader)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_cmd(x=1.0, y=2.0, z=1.5, yaw=0.4):
    return SimpleNamespace(
        position=SimpleNamespace(x=x, y=y, z=z),
        yaw=yaw,
    )


def make_odom(x=0.0, y=0.0, z=1.5):
    return SimpleNamespace(
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=z))
        )
    )


def test_rejects_non_finite_command(bridge_module):
    assert bridge_module.SuperMrsBridge.is_finite_command(make_cmd()) is True
    assert bridge_module.SuperMrsBridge.is_finite_command(make_cmd(x=math.nan)) is False
    assert bridge_module.SuperMrsBridge.is_finite_command(make_cmd(yaw=math.inf)) is False


def test_rejects_low_altitude(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.min_altitude = 0.5
    bridge.max_altitude = 3.0
    assert bridge.passes_altitude_gate(make_cmd(z=0.8)) is True
    assert bridge.passes_altitude_gate(make_cmd(z=0.2)) is False
    assert bridge.passes_altitude_gate(make_cmd(z=3.4)) is False


def test_rejects_large_reference_step(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.max_reference_step = 2.0
    bridge.require_odom = True
    assert bridge.passes_step_gate(make_cmd(x=1.0, y=0.0, z=1.5), make_odom()) is True
    assert bridge.passes_step_gate(make_cmd(x=4.0, y=0.0, z=1.5), make_odom()) is False
    assert bridge.passes_step_gate(make_cmd(x=1.0, y=0.0, z=1.5), None) is False


def test_make_reference_request(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.world_frame = "uav1/world_origin"
    req = bridge.make_reference_request(make_cmd(x=3.0, y=-1.0, z=2.0, yaw=1.2))
    assert req.header.frame_id == "uav1/world_origin"
    assert req.reference.position.x == 3.0
    assert req.reference.position.y == -1.0
    assert req.reference.position.z == 2.0
    assert req.reference.heading == 1.2


def test_fixed_reference_z_overrides_super_command_z(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.reference_z_override = 2.0
    req = bridge.make_reference_request(make_cmd(x=3.0, y=-1.0, z=2.4, yaw=0.0))
    assert req.reference.position.z == 2.0


def test_altitude_gate_uses_fixed_reference_z_when_configured(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.min_altitude = 0.8
    bridge.max_altitude = 1.6
    bridge.reference_z_override = 1.0
    assert bridge.passes_altitude_gate(make_cmd(z=3.4)) is True


def test_clamps_reference_step_instead_of_rejecting(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.max_reference_step = 2.0
    req = bridge.make_reference_request(make_cmd(x=0.0, y=5.0, z=2.0))
    bridge.clamp_reference_step(req, make_odom(x=0.0, y=0.0, z=2.0))
    assert req.reference.position.x == pytest.approx(0.0)
    assert req.reference.position.y == pytest.approx(2.0)
    assert req.reference.position.z == pytest.approx(2.0)


def test_sanitize_preserves_reference_z_override_after_clamp(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.max_reference_step = 2.0
    bridge.reference_z_override = 1.0
    bridge.min_altitude = 0.8
    bridge.max_altitude = 1.6
    # Odom is far below the override, and the target is far away, so clamp
    # would otherwise pull z toward the odom.z value (~ -2.0).
    req = bridge.make_reference_request(make_cmd(x=-2.0, y=20.0, z=1.0))
    odom = make_odom(x=-2.0, y=0.0, z=-2.0)
    bridge.clamp_reference_step(req, odom)
    assert bridge.sanitize_reference_altitude(req) is True
    assert req.reference.position.z == pytest.approx(1.0)


def test_sanitize_rejects_reference_outside_altitude_bounds(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.reference_z_override = float("nan")
    bridge.min_altitude = 0.8
    bridge.max_altitude = 1.6
    req = bridge.make_reference_request(make_cmd(x=0.0, y=1.0, z=3.0))
    assert bridge.sanitize_reference_altitude(req) is False
    req_low = bridge.make_reference_request(make_cmd(x=0.0, y=1.0, z=-0.5))
    assert bridge.sanitize_reference_altitude(req_low) is False


def test_sanitize_keeps_in_range_reference_unchanged(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.reference_z_override = float("nan")
    bridge.min_altitude = 0.8
    bridge.max_altitude = 1.6
    req = bridge.make_reference_request(make_cmd(x=0.0, y=1.0, z=1.2))
    assert bridge.sanitize_reference_altitude(req) is True
    assert req.reference.position.z == pytest.approx(1.2)


def test_direct_goal_altitude_preserved_after_clamp(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.max_reference_step = 0.5
    bridge.reference_z_override = 1.0
    bridge.min_altitude = 0.8
    bridge.max_altitude = 1.6
    goal = SimpleNamespace(
        pose=SimpleNamespace(
            position=SimpleNamespace(x=-2.0, y=101.0, z=1.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )
    )
    req = bridge.make_direct_goal_request(goal)
    odom = make_odom(x=-2.2, y=21.8, z=-2.12)
    bridge.clamp_reference_step(req, odom)
    assert bridge.sanitize_reference_altitude(req) is True
    assert req.reference.position.z == pytest.approx(1.0)


def test_obstacle_guard_blocks_reference_near_segment(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.obstacle_guard_enabled = True
    bridge.require_obstacle_cloud = True
    bridge.obstacle_clearance = 0.8
    bridge.latest_cloud_points = [(0.1, 2.0, 1.9)]
    req = bridge.make_reference_request(make_cmd(x=0.0, y=4.0, z=2.0))
    assert bridge.reference_path_clear(req, make_odom(x=0.0, y=0.0, z=2.0)) is False


def test_obstacle_guard_allows_reference_with_clear_segment(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.obstacle_guard_enabled = True
    bridge.require_obstacle_cloud = True
    bridge.obstacle_clearance = 0.8
    bridge.latest_cloud_points = [(4.0, 2.0, 1.9)]
    req = bridge.make_reference_request(make_cmd(x=0.0, y=4.0, z=2.0))
    assert bridge.reference_path_clear(req, make_odom(x=0.0, y=0.0, z=2.0)) is True


def test_obstacle_guard_blocks_when_cloud_required_but_missing(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.obstacle_guard_enabled = True
    bridge.require_obstacle_cloud = True
    bridge.latest_cloud_points = None
    req = bridge.make_reference_request(make_cmd(x=0.0, y=4.0, z=2.0))
    assert bridge.reference_path_clear(req, make_odom(x=0.0, y=0.0, z=2.0)) is False


def test_transform_point_applies_translation_and_rotation(bridge_module):
    transform = SimpleNamespace(
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=10.0, y=0.0, z=0.5),
            rotation=SimpleNamespace(
                x=0.0,
                y=0.0,
                z=math.sin(math.pi / 4.0),
                w=math.cos(math.pi / 4.0),
            ),
        )
    )
    point = bridge_module.SuperMrsBridge.transform_point((1.0, 0.0, 2.0), transform)
    assert point[0] == pytest.approx(10.0)
    assert point[1] == pytest.approx(1.0)
    assert point[2] == pytest.approx(2.5)


def test_cloud_callback_stores_points_in_world_frame(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.world_frame = "world"
    bridge.tf_buffer = SimpleNamespace(
        lookup_transform=lambda target, source, stamp, timeout: SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=5.0, y=-1.0, z=0.5),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        )
    )
    msg = SimpleNamespace(
        header=SimpleNamespace(frame_id="sensor", stamp="stamp"),
        width=1, height=1,
        points=[(1.0, 2.0, 3.0)],
    )
    bridge.cloud_callback(msg)
    assert bridge.latest_cloud_points == [(6.0, 1.0, 3.5)]


def test_cloud_callback_drops_self_reflection_points(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.world_frame = "world"
    bridge.max_cloud_points = 100
    bridge.min_self_radius = 0.8
    bridge.tf_buffer = SimpleNamespace(
        lookup_transform=lambda target, source, stamp, timeout: SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        )
    )
    pts = [
        (0.2, 0.0, 0.0),   # inside self radius → drop
        (0.5, 0.0, 0.0),   # inside self radius → drop
        (0.0, 0.79, 0.0),  # just inside → drop
        (1.0, 0.0, 0.0),   # keep
        (2.0, -1.0, 0.5),  # keep
    ]
    msg = SimpleNamespace(
        header=SimpleNamespace(frame_id="sensor", stamp="stamp"),
        width=len(pts), height=1,
        points=pts,
    )
    bridge.cloud_callback(msg)
    xs = sorted(p[0] for p in bridge.latest_cloud_points)
    assert xs == [1.0, 2.0]


def test_cloud_callback_uniformly_decimates_when_over_budget(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.world_frame = "world"
    bridge.max_cloud_points = 4
    bridge.min_self_radius = 0.0
    bridge.tf_buffer = SimpleNamespace(
        lookup_transform=lambda target, source, stamp, timeout: SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        )
    )
    # 16 points; budget 4. stride should be 4, so the callback keeps
    # indices 0, 4, 8, 12 — evenly spread across the full scan instead
    # of the first four elevations.
    pts = [(float(i), 0.0, 0.0) for i in range(16)]
    msg = SimpleNamespace(
        header=SimpleNamespace(frame_id="sensor", stamp="stamp"),
        width=16, height=1,
        points=pts,
    )
    bridge.cloud_callback(msg)
    xs = sorted(p[0] for p in bridge.latest_cloud_points)
    assert xs == [0.0, 4.0, 8.0, 12.0]


def test_cloud_callback_no_decimation_when_under_budget(bridge_module):
    bridge = bridge_module.SuperMrsBridge()
    bridge.world_frame = "world"
    bridge.max_cloud_points = 100
    bridge.min_self_radius = 0.0
    bridge.tf_buffer = SimpleNamespace(
        lookup_transform=lambda target, source, stamp, timeout: SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        )
    )
    pts = [(float(i), 0.0, 0.0) for i in range(5)]
    msg = SimpleNamespace(
        header=SimpleNamespace(frame_id="sensor", stamp="stamp"),
        width=5, height=1,
        points=pts,
    )
    bridge.cloud_callback(msg)
    assert len(bridge.latest_cloud_points) == 5


def test_mission_manager_splits_far_goal_into_local_step(mission_module):
    manager = mission_module.SuperMrsMissionManager()
    manager.world_frame = "world"
    manager.altitude = 1.0
    manager.local_step = 6.0
    final_goal = manager.make_pose(100.0, 0.0, 1.0)
    goal = manager.straight_goal(SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal)
    assert goal.pose.position.x == pytest.approx(6.0)
    assert goal.pose.position.y == pytest.approx(0.0)
    assert goal.pose.position.z == pytest.approx(1.0)


def test_mission_manager_generates_lateral_bypass_goal(mission_module):
    manager = mission_module.SuperMrsMissionManager()
    manager.world_frame = "world"
    manager.altitude = 1.0
    manager.local_step = 6.0
    manager.forward_step = 4.0
    manager.bypass_offsets = [2.0]
    final_goal = manager.make_pose(100.0, 0.0, 1.0)
    goal = manager.bypass_goal(SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal)
    assert goal.pose.position.x == pytest.approx(4.0)
    assert goal.pose.position.y == pytest.approx(2.0)
    assert goal.pose.position.z == pytest.approx(1.0)


def test_mission_manager_uses_tree_model_path_for_local_goal(mission_module):
    manager = mission_module.SuperMrsMissionManager()
    manager.world_frame = "world"
    manager.altitude = 1.0
    manager.local_step = 5.0
    manager.sim_tree_planner_enabled = True
    manager.tree_positions = [(0.0, 3.0)]
    manager.tree_clearance = 1.0
    manager.tree_grid_resolution = 0.5
    manager.tree_search_lateral_limit = 5.0
    final_goal = manager.make_pose(0.0, 12.0, 1.0)

    goal = manager.tree_path_goal(SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal)

    assert goal is not None
    assert abs(goal.pose.position.x) >= 1.0
    assert 2.0 <= goal.pose.position.y <= 6.0
    assert goal.pose.position.z == pytest.approx(1.0)


def _make_manager_with_cloud_defaults(mission_module, cloud):
    manager = mission_module.SuperMrsMissionManager()
    manager.world_frame = "world"
    manager.altitude = 1.0
    manager.cloud_candidates_enabled = True
    manager.candidate_min_clearance = 0.5
    manager.candidate_step_sizes = [0.5, 1.0, 1.5]
    manager.candidate_angles_deg = [0.0, -30.0, 30.0, -60.0, 60.0, -90.0, 90.0]
    manager.candidate_vertical_margin = 0.5
    manager.candidate_clearance_weight = 0.2
    manager.latest_cloud_points = cloud
    return manager


def test_cloud_candidate_prefers_forward_when_clear(mission_module):
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=[])
    final_goal = manager.make_pose(0.0, 20.0, 1.0)
    goal = manager.cloud_candidate_goal(SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal)
    assert goal is not None
    # Goal direction is along +y. Clear cloud, so the best candidate should
    # be the largest forward step with zero lateral offset.
    assert goal.pose.position.y > 0.0
    assert abs(goal.pose.position.x) < 0.1
    assert goal.pose.position.z == pytest.approx(1.0)


def test_cloud_candidate_sidesteps_frontal_obstacle(mission_module):
    # Obstacle directly in front of the UAV at 1 m along the goal axis.
    cloud = [(0.0, 1.0, 1.0)]
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=cloud)
    manager.candidate_min_clearance = 0.6
    final_goal = manager.make_pose(0.0, 20.0, 1.0)
    goal = manager.cloud_candidate_goal(SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal)
    assert goal is not None
    # The planner must NOT drive the UAV straight into the obstacle. It
    # should pick a lateral detour in x.
    assert abs(goal.pose.position.x) >= 0.3
    assert goal.pose.position.z == pytest.approx(1.0)


def test_cloud_candidate_returns_none_when_all_blocked(mission_module):
    # Ring of obstacles within the min clearance radius blocks every
    # candidate direction.
    cloud = []
    for deg in range(0, 360, 10):
        rad = math.radians(deg)
        cloud.append((0.2 * math.cos(rad), 0.2 * math.sin(rad), 1.0))
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=cloud)
    final_goal = manager.make_pose(0.0, 20.0, 1.0)
    goal = manager.cloud_candidate_goal(SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal)
    assert goal is None


def test_cloud_candidate_disabled_returns_none(mission_module):
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=[])
    manager.cloud_candidates_enabled = False
    final_goal = manager.make_pose(0.0, 20.0, 1.0)
    goal = manager.cloud_candidate_goal(SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal)
    assert goal is None


def test_cloud_candidate_ignores_points_above_band(mission_module):
    # Obstacle well above the candidate vertical band; candidates should
    # still be clear.
    cloud = [(0.0, 1.0, 5.0)]
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=cloud)
    final_goal = manager.make_pose(0.0, 20.0, 1.0)
    goal = manager.cloud_candidate_goal(SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal)
    assert goal is not None
    assert abs(goal.pose.position.x) < 0.1


def test_cloud_candidate_uses_current_odom_z_not_altitude(mission_module):
    # UAV is still at its takeoff height z=1.5 while the configured hover
    # altitude is 1.0. Obstacles in the point cloud cluster near z=1.5
    # (typical tree/building scan at current height) must still be seen
    # by the clearance box, not filtered out because the box is glued to
    # altitude=1.0.
    cloud = [(0.0, 1.0, 1.5)]
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=cloud)
    manager.candidate_min_clearance = 0.6
    manager.candidate_vertical_margin = 0.5
    manager.altitude = 1.0
    final_goal = manager.make_pose(0.0, 20.0, 1.0)
    goal = manager.cloud_candidate_goal(
        SimpleNamespace(x=0.0, y=0.0, z=1.5), final_goal
    )
    assert goal is not None
    # Forward candidates pass through the obstacle's z band via the
    # slanted start->end segment; the planner must detour laterally.
    assert abs(goal.pose.position.x) >= 0.3


def test_cloud_candidate_force_lateral_rejects_forward_even_when_clear(mission_module):
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=[])
    manager.min_forward_angle_when_blocked_deg = 30.0
    final_goal = manager.make_pose(0.0, 20.0, 1.0)
    goal = manager.cloud_candidate_goal(
        SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal, force_lateral=True
    )
    assert goal is not None
    # Any forward-leaning candidate is filtered out; the chosen direction
    # must have a lateral component at least tan(30deg) of its forward
    # component.
    heading = math.atan2(goal.pose.position.y, goal.pose.position.x)
    # Heading measured from +x; base direction is +y (heading=pi/2). Lateral
    # offset means |heading - pi/2| >= 30deg.
    assert abs(heading - math.pi / 2.0) >= math.radians(30.0) - 1.0e-6


def test_cloud_candidate_force_lateral_still_respects_obstacles(mission_module):
    # Obstacle sitting along the 30deg candidate direction so only the
    # other side is safe.
    cloud = [(math.sin(math.radians(30.0)) * 1.0, math.cos(math.radians(30.0)) * 1.0, 1.0)]
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=cloud)
    manager.candidate_min_clearance = 0.6
    manager.min_forward_angle_when_blocked_deg = 30.0
    final_goal = manager.make_pose(0.0, 20.0, 1.0)
    goal = manager.cloud_candidate_goal(
        SimpleNamespace(x=0.0, y=0.0, z=1.0), final_goal, force_lateral=True
    )
    assert goal is not None
    # Blocked side has positive x; safe side is negative x.
    assert goal.pose.position.x < 0.0


class _FakeRosTime:
    def __init__(self, secs):
        self.secs = secs

    def __sub__(self, other):
        return SimpleNamespace(to_sec=lambda: self.secs - other.secs)


def test_mission_spin_once_does_not_deadlock_with_cloud_candidates(mission_module):
    manager = _make_manager_with_cloud_defaults(mission_module, cloud=[])
    manager.latest_odom = make_odom(x=0.0, y=0.0, z=1.0)
    manager.final_goal = manager.make_pose(0.0, 20.0, 1.0)
    published = []
    manager.local_goal_pub = SimpleNamespace(publish=lambda msg: published.append(msg))

    thread = threading.Thread(target=lambda: manager.spin_once(_FakeRosTime(1.0)))
    thread.daemon = True
    thread.start()
    thread.join(timeout=0.5)

    assert not thread.is_alive()
    assert published
