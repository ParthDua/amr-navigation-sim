"""branch_mission (Task B): branching-corridor mission as a py_trees behaviour tree.

Tree (memory=True everywhere: a finished child is not re-ticked):

  Once (OneShot)          run the mission a single time
  └ BranchMission (Sequence)
  ├── WaitForNav2          custom: bt_navigator lifecycle state == active
  ├── Explore B1 (Selector)                 <- one per designated branch, in config order
  │   ├── Visit B1 (Sequence)
  │   │   ├── Nav: B1 junction              py_trees_ros action client (NavigateToPose)
  │   │   ├── Timeout(Nav: B1 goal)         fails if Nav2 fails or takes > branch_timeout
  │   │   ├── Classify B1 end               custom: LiDAR says dead end or open end
  │   │   └── Nav: back to B1 junction      = return to the main corridor
  │   └── Recover B1 (FailureIsSuccess(Sequence))   only runs if Visit failed
  │       ├── Report B1 blocked/skipped
  │       └── Nav: back to B1 junction
  ├── ... B2, B3, B4
  ├── Nav: Home
  └── Report mission done

Recovery from the blocked branch = skip it and return to the corridor (Nav2's own behaviour tree
has already tried replanning, clearing costmaps, spinning and backing up before it reports
failure). The 'expected' field in the config is NOT used by the logic; it is only compared
with what the robot found, in the final report.
"""
import json
import math

import py_trees
import py_trees_ros
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

S = py_trees.common.Status


def nav_goal(x, y, yaw, frame='map'):
    g = NavigateToPose.Goal()
    g.pose = PoseStamped()
    g.pose.header.frame_id = frame
    g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
    g.pose.pose.orientation.z = math.sin(yaw / 2.0)
    g.pose.pose.orientation.w = math.cos(yaw / 2.0)
    return g


class Mission:
    """Shared state for the custom behaviours: ROS handles, latest scan, results, events."""

    def __init__(self, node):
        self.node = node
        self.scan = None
        self.results = {}
        self.t0 = None
        self.pub = node.create_publisher(String, '/mission/events', 10)
        node.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        self.scan = msg

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def emit(self, event, **kw):
        kw.update(event=event, t=round(self.now(), 3))
        self.pub.publish(String(data=json.dumps(kw)))
        self.node.get_logger().info(f'EVENT {json.dumps(kw)}')


class WaitForNav2(py_trees.behaviour.Behaviour):
    """RUNNING until bt_navigator reports lifecycle state 'active' (it rejects goals before)."""

    def __init__(self, mission):
        super().__init__('WaitForNav2')
        self.m = mission
        self.client = mission.node.create_client(GetState, '/bt_navigator/get_state')
        self.future = None

    def update(self):
        if self.future is None:
            if not self.client.service_is_ready():
                return S.RUNNING
            self.future = self.client.call_async(GetState.Request())
            return S.RUNNING
        if not self.future.done():
            return S.RUNNING
        label = self.future.result().current_state.label
        self.future = None
        if label == 'active':
            self.m.t0 = self.m.now()
            self.m.emit('mission_start', mission='branches')
            return S.SUCCESS
        return S.RUNNING


class ClassifyEnd(py_trees.behaviour.Behaviour):
    """At the branch goal (facing along the branch): dead end if the LiDAR sees walls close ahead
    AND close on both sides (a narrow closed corridor); otherwise the branch opens into a room."""

    def __init__(self, mission, branch, front_max, side_max):
        super().__init__(f'Classify {branch} end')
        self.m, self.branch = mission, branch
        self.front_max, self.side_max = front_max, side_max

    def sector_min(self, scan, centre, half_width=math.radians(15)):
        best = math.inf
        for i, r in enumerate(scan.ranges):
            a = scan.angle_min + i * scan.angle_increment
            d = math.atan2(math.sin(a - centre), math.cos(a - centre))
            if abs(d) <= half_width and scan.range_min <= r <= scan.range_max:
                best = min(best, r)
        return best

    def update(self):
        scan = self.m.scan
        if scan is None:
            return S.RUNNING
        # LiDAR frame is not rotated relative to the robot: angle 0 = straight ahead.
        front = self.sector_min(scan, 0.0)
        left = self.sector_min(scan, math.pi / 2)
        right = self.sector_min(scan, -math.pi / 2)
        dead_end = front < self.front_max and left < self.side_max and right < self.side_max
        kind = 'dead_end' if dead_end else 'open_end'
        self.m.results[self.branch] = {'outcome': 'visited', 'found': kind,
                                       'front': round(front, 2), 'left': round(left, 2),
                                       'right': round(right, 2)}
        self.m.emit('branch_end', branch=self.branch, found=kind, front=round(front, 2),
                    left=round(left, 2), right=round(right, 2))
        return S.SUCCESS


class Report(py_trees.behaviour.Behaviour):
    """Records a skipped branch (or the mission end) and always succeeds."""

    def __init__(self, mission, name, fn):
        super().__init__(name)
        self.m, self.fn = mission, fn

    def update(self):
        self.fn(self.m)
        return S.SUCCESS


def nav(name, x, y, yaw):
    return py_trees_ros.action_clients.FromConstant(
        name=name, action_type=NavigateToPose, action_name='navigate_to_pose',
        action_goal=nav_goal(x, y, yaw))


def build_tree(mission, cfg):
    root = py_trees.composites.Sequence('BranchMission', memory=True)
    root.add_child(WaitForNav2(mission))
    for b in cfg['branches']:
        name = b['name']
        jx, jy, jyaw = b['junction']
        gx, gy, gyaw = b['goal']
        visit = py_trees.composites.Sequence(f'Visit {name}', memory=True, children=[
            nav(f'Nav: {name} junction', jx, jy, gyaw),
            py_trees.decorators.Timeout(name=f'Timeout {name}', duration=cfg['branch_timeout'],
                                        child=nav(f'Nav: {name} goal', gx, gy, gyaw)),
            ClassifyEnd(mission, name, cfg['dead_end_front_max'], cfg['dead_end_side_max']),
            nav(f'Nav: back to {name} junction', jx, jy, jyaw),
        ])

        def skipped(m, name=name):
            m.results[name] = {'outcome': 'skipped', 'found': 'blocked_or_unreachable'}
            m.emit('branch_skipped', branch=name, reason='navigation to branch goal failed')

        recover = py_trees.decorators.FailureIsSuccess(
            name=f'Recover {name}',
            child=py_trees.composites.Sequence(f'Skip {name}', memory=True, children=[
                Report(mission, f'Report {name} skipped', skipped),
                nav(f'Nav: return to corridor at {name}', jx, jy, jyaw),
            ]))
        root.add_child(py_trees.composites.Selector(f'Explore {name}', memory=True,
                                                    children=[visit, recover]))
    hx, hy, hyaw = cfg['home']
    root.add_child(nav('Nav: Home', hx, hy, hyaw))

    def done(m):
        expected = {b['name']: b.get('expected', '') for b in cfg['branches']}
        m.emit('mission_done', outcome='DONE', mission_time=round(m.now() - (m.t0 or m.now()), 2),
               branches=m.results, expected=expected)

    root.add_child(Report(mission, 'Report mission done', done))
    # OneShot: once the mission finished (success or failure) keep that result instead of
    # re-ticking the root, which would start the whole mission again.
    return py_trees.decorators.OneShot(name='Once', child=root,
                                       policy=py_trees.common.OneShotPolicy.ON_COMPLETION)


def main():
    rclpy.init()
    node = rclpy.create_node('branch_mission')
    for n, d in [('branch_timeout', 60.0), ('dead_end_front_max', 1.3),
                 ('dead_end_side_max', 1.0), ('home', [1.0, 0.0, 0.0]), ('tick_ms', 200),
                 ('branch_names', ['B1']), ('branch_junctions', [0.0]), ('branch_goals', [0.0]),
                 ('branch_expected', [''])]:
        node.declare_parameter(n, d)
    g = lambda n: node.get_parameter(n).value  # noqa: E731
    names, js, gs = g('branch_names'), g('branch_junctions'), g('branch_goals')
    exp = g('branch_expected')
    cfg = {'branch_timeout': g('branch_timeout'), 'dead_end_front_max': g('dead_end_front_max'),
           'dead_end_side_max': g('dead_end_side_max'), 'home': g('home'),
           'branches': [{'name': n, 'junction': js[3 * i:3 * i + 3], 'goal': gs[3 * i:3 * i + 3],
                         'expected': exp[i] if i < len(exp) else ''}
                        for i, n in enumerate(names)]}
    mission = Mission(node)
    tree = py_trees_ros.trees.BehaviourTree(build_tree(mission, cfg))
    tree.setup(node=node, timeout=15.0)
    finished = {'done': False}

    def post_tick(t):
        if t.root.status in (S.SUCCESS, S.FAILURE) and not finished['done']:
            finished['done'] = True
            node.get_logger().info('tree finished: ' + str(t.root.status) + '\n' +
                                   py_trees.display.unicode_tree(t.root, show_status=True))

    tree.tick_tock(period_ms=g('tick_ms'), post_tick_handler=post_tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl-C / launch SIGINT
        pass
    except Exception:   # Humble: SIGINT can invalidate the context mid-spin (RCLError)
        if rclpy.ok():
            raise
    finally:
        tree.shutdown()
        rclpy.try_shutdown()
