"""Usage (inside the distrobox, base.launch.py running with safety:=false, spawn x=-3 y=-0.4):
    python3 scripts/odom_square_check.py -3.0 -0.4
Phase 1 check; replaced by amr_evaluation square_drive + metrics in Phase 7.
"""
"""Drive a fixed open-loop pattern on /cmd_vel_safe and compare wheel odom / EKF with ground truth.

Spawn pose is (sx, sy, 0): odom-frame truth = ground truth - spawn.
"""
import math, sys, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

SX, SY = float(sys.argv[1]), float(sys.argv[2])
TOPIC = sys.argv[3] if len(sys.argv) > 3 else '/cmd_vel_safe'
# (duration s, vx, wz): forward, turn left 90deg, forward, turn, ... (a rough square)
PLAN = []
for _ in range(8):
    PLAN += [(0.8 / 0.3, 0.3, 0.0), (math.pi / 2 / 0.5 + 0.0, 0.0, 0.5)]
PLAN += [(1.0, 0.0, 0.0)]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class C(Node):
    def __init__(self):
        super().__init__('odomcheck', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(Twist, TOPIC, 10)
        self.last = {}
        for t in ['/odom/wheel', '/odometry/filtered', '/ground_truth/odom']:
            self.create_subscription(Odometry, t, lambda m, t=t: self.last.__setitem__(t, m), 10)
        self.imu_cov = None
        self.create_subscription(Imu, '/imu/data', lambda m: setattr(self, 'imu_cov', m.angular_velocity_covariance[8]), 10)
        self.i, self.t0 = 0, None
        self.err = {'/odom/wheel': [], '/odometry/filtered': []}
        self.create_timer(0.05, self.tick)
        self.done = False

    def pose(self, t):
        m = self.last[t]
        p = m.pose.pose
        if t == '/ground_truth/odom':
            return p.position.x - SX, p.position.y - SY, yaw(p.orientation)
        return p.position.x, p.position.y, yaw(p.orientation)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if len(self.last) < 3 or now == 0:
            return
        if self.t0 is None:
            self.t0 = now
        while self.i < len(PLAN) and now - self.t0 > PLAN[self.i][0]:
            self.t0 += PLAN[self.i][0]; self.i += 1
        cmd = Twist()
        if self.i < len(PLAN):
            cmd.linear.x, cmd.angular.z = PLAN[self.i][1], PLAN[self.i][2]
        self.pub.publish(cmd)
        gx, gy, gth = self.pose('/ground_truth/odom')
        for t in self.err:
            x, y, th = self.pose(t)
            self.err[t].append((math.hypot(x - gx, y - gy), abs(math.atan2(math.sin(th - gth), math.cos(th - gth)))))
        if self.i >= len(PLAN):
            self.done = True


rclpy.init()
n = C()
while rclpy.ok() and not n.done:
    rclpy.spin_once(n, timeout_sec=0.1)
print('imu gyro z variance in msg:', n.imu_cov)
gx, gy, gth = n.pose('/ground_truth/odom')
print('ground truth final (odom frame): x=%.3f y=%.3f yaw=%.3f' % (gx, gy, gth))
for t, e in n.err.items():
    x, y, th = n.pose(t)
    rms = math.sqrt(sum(a * a for a, _ in e) / len(e))
    print('%-20s final x=%.3f y=%.3f yaw=%.3f | final pos err %.3f m, yaw err %.3f rad | RMS pos err %.3f m | max %.3f m'
          % (t, x, y, th, e[-1][0], e[-1][1], rms, max(a for a, _ in e)))
