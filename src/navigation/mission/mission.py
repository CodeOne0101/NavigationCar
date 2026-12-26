#!/usr/bin/env python3
"""键盘和导航互斥使用底盘，共享传感器检查、授权握手与限速。"""
import csv
from dataclasses import dataclass
from datetime import datetime
from math import atan2, ceil, cos, floor, hypot, isfinite, pi, sin
from pathlib import Path
from time import monotonic

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, PoseStamped, Twist, TwistStamped
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_interfaces.msg import ChassisStatus, LocalizationStatus, ObstacleStatus, OdometryStatus
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, UInt16
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from proximity import Proximity


WAIT_CLOUD = '等待本帧近场点云'


@dataclass
class Point:
    x: float
    y: float
    yaw: float = 0.0
    kind: str = 'stop'


def yaw(q):
    return atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def distance(a, b):
    return hypot(a.x-b.x, a.y-b.y)


def line_error(p, a, b):
    dx, dy = b.x-a.x, b.y-a.y
    u = min(1., max(0., ((p.x-a.x)*dx+(p.y-a.y)*dy)/max(1e-9, dx*dx+dy*dy)))
    return hypot(p.x-a.x-u*dx, p.y-a.y-u*dy)


def segment(a, b):
    count = max(1, ceil(distance(a, b)/0.05))
    heading = atan2(b.y-a.y, b.x-a.x)
    return [Point(a.x+(b.x-a.x)*i/count, a.y+(b.y-a.y)*i/count, heading)
            for i in range(count)] + [b]


def relative(p, origin):
    c, s = cos(origin.yaw), sin(origin.yaw)
    return Point(origin.x+c*p.x-s*p.y, origin.y+s*p.x+c*p.y, origin.yaw+p.yaw, p.kind)


def load_route(path, mode):
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict) or data.get('mode') != mode:
        raise ValueError('路线 mode 必须和启动模式相同')
    points = []
    for raw in data['waypoints']:
        p = Point(float(raw['x']), float(raw['y']), float(raw.get('yaw', 0.0)), raw['type'])
        if p.kind not in ('pass', 'stop') or not all(isfinite(v) for v in (p.x, p.y, p.yaw)):
            raise ValueError('无效路点')
        if max(abs(p.x), abs(p.y)) > 1000:
            raise ValueError('检查路线坐标是否使用米')
        points.append(p)
    if not points or points[-1].kind != 'stop':
        raise ValueError('终点必须为 stop')
    return points


class Mission(Node):
    def __init__(self):
        super().__init__('mission')

        def param(key, default):
            return self.declare_parameter(key, default).value

        self.mode = param('mode', 'odom')
        self.frame = 'odom' if self.mode == 'odom' else 'map'
        self.hardware = param('hardware', False)
        self.route = param('route', '')
        self.runs = Path(param('run_dir', 'output/runs'))
        self.speed = param('max_speed', 0.80)
        self.corner = param('corner_speed', 0.64)
        self.max_w = param('max_yaw_rate', 1.50)
        self.keyboard_speed = param('keyboard_max_speed', self.speed)
        self.keyboard_w = param('keyboard_max_yaw_rate', self.max_w)
        self.active = False
        self.manual = False
        self.paused = None
        self.wait_release = False
        self.cloud_pending = False
        self.guard = Proximity(param('half_length', .25), param('half_width', .25),
                               param('stop_margin', .20), param('slow_margin', .48))
        self.create_subscription(PointCloud2, '/perception/near_obstacles', self.guard.update,
                                 qos_profile_sensor_data)
        self.ticket = 0
        self.goal_handle = self.log = None
        self.messages = {}
        self.velocity = Twist()
        self.last_cmd = 0.
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.reference = self.create_publisher(RosPath, '/mission/reference', durable)
        self.waypoints = self.create_publisher(PoseArray, '/mission/waypoints', durable)
        self.actual = self.create_publisher(RosPath, '/mission/actual', 1)
        self.path = self.create_publisher(RosPath, '/mission/path', 1)
        self.events = self.create_publisher(String, '/mission/status', durable)
        self.limited = self.create_publisher(Twist, '/nav/limited', 1)
        self.grant_pub = self.create_publisher(UInt16, '/mission/grant', 1)
        topics = [(Odometry, '/odom'), (OdometryStatus, '/odometry/status'),
                  (ObstacleStatus, '/perception/obstacle_status')]
        if self.mode != 'mapping':
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
            self.controller = ActionClient(self, FollowPath, '/follow_path')
            topics.append((OccupancyGrid, '/global_costmap/costmap'))
            self.create_subscription(Twist, '/nav/velocity', self.control, 1)
            self.create_subscription(PoseStamped, '/goal_pose', self.goal, 1)
            self.create_service(Trigger, '/mission/start', self.start)
        if self.mode == 'prior':
            topics.append((LocalizationStatus, '/localization/status'))
        if self.hardware:
            topics.append((ChassisStatus, '/chassis/status'))
        for cls, topic in topics:
            self.create_subscription(cls, topic, lambda msg, key=topic: self.receive(key, msg), 1)
        self.create_subscription(TwistStamped, '/teleop/velocity', self.key_velocity, 1)
        self.create_service(Trigger, '/mission/manual', self.start_manual)
        self.create_service(Trigger, '/mission/cancel', self.cancel)
        self.create_timer(0.05, self.tick)
        choices = '键盘建图' if self.mode == 'mapping' else '键盘、/mission/start 或 RViz 目标'
        self.report('等待' + choices + ('' if self.hardware else '，USB 已关闭'))

    def report(self, text):
        self.get_logger().info(text)
        self.events.publish(String(data=text))

    def receive(self, key, msg):
        self.messages[key] = (msg, monotonic())
        if not self.active:
            return
        if key == '/chassis/status' and (not self.authorized(msg) or msg.grant != self.grant):
            self.finish('控制权变化或底盘故障')
        elif key == '/odometry/status' and msg.state != msg.TRACKING:
            if msg.state == msg.DEGRADED:
                self.pause('里程计暂时降级 ' + msg.reason)
            else:
                self.finish('里程计失效 ' + msg.reason)
        elif key == '/localization/status' and msg.state != msg.CONFIRMED:
            if msg.state == msg.DEGRADED:
                self.pause('先验配准暂时降级 ' + msg.reason)
            else:
                self.finish('先验定位失效 ' + msg.reason)
        elif key == '/perception/obstacle_status' and not msg.valid:
            if msg.recoverable:
                self.pause(msg.reason)
            else:
                self.finish('障碍观测失效 ' + msg.reason)

    def pause(self, reason):
        if self.paused is not None:
            return
        self.paused = monotonic()
        self.last_cmd = 0.
        self.velocity = Twist()
        self.limited.publish(Twist())
        # 旧规划结果不能在恢复后接管速度，保留当前必经点重新规划。
        if not self.manual and self.phase != 'arming':
            self.wait_for_path()
        self.report('感知暂停，' + reason)

    def age(self, stamp):
        return (self.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds)*1e-9

    def reading(self, topic, limit):
        msg, received = self.messages.get(topic, (None, 0))
        if msg is None or monotonic()-received > limit or not -0.05 <= self.age(msg.header.stamp) <= limit:
            raise ValueError(f'{topic} 尚未就绪或已超时')
        return msg

    @staticmethod
    def authorized(msg):
        return msg.mode == 2 and msg.grant != 0 and msg.motors == 0x0f and msg.fault == 0

    def check(self, manual):
        self.odom = self.reading('/odom', 0.25)
        odom = self.reading('/odometry/status', 0.25)
        perception = self.reading('/perception/obstacle_status', 0.30)
        if (odom.state not in (odom.TRACKING, odom.DEGRADED) or
                not -0.05 <= self.age(odom.last_valid_stamp) <= 0.25):
            raise ValueError('里程计未稳定 ' + odom.reason)
        if (not -0.05 <= self.age(perception.sample_stamp) <= 0.30 or
                (not perception.valid and not perception.recoverable)):
            raise ValueError('雷达观测失效，' + (perception.reason or '采样超时'))
        self.clearance = perception.clearance
        wait = ''
        near = Time.from_msg(perception.near_stamp).nanoseconds
        if not perception.valid:
            wait = perception.reason or '等待有效观测'
        elif not near or not -0.05 <= (self.get_clock().now().nanoseconds - self.guard.stamp)*1e-9 <= .30:
            wait = '近场点云缺失或已超时'
        elif self.guard.stamp < near:
            wait = WAIT_CLOUD
        if odom.state == odom.DEGRADED:
            wait = '里程计暂时降级'
        if self.mode == 'prior':
            loc = self.reading('/localization/status', 0.35)
            if (loc.state not in (loc.CONFIRMED, loc.DEGRADED) or
                    not -0.05 <= self.age(loc.last_valid_stamp) <= 1.5):
                raise ValueError('先验配准未确认 ' + loc.reason)
            if loc.state == loc.DEGRADED:
                wait = '先验配准暂时降级'
        if self.hardware:
            self.board = self.reading('/chassis/status', 0.20)
            if not self.authorized(self.board):
                raise ValueError(f'底盘尚未授权，请检查电机反馈、保护状态和使能配置。mode={self.board.mode} '
                                 f'grant={self.board.grant} motors={self.board.motors:#04x} '
                                 f'fault={self.board.fault:#06x}')
        if manual:
            keyboards = self.count_publishers('/teleop/velocity')
            if not keyboards:
                raise ValueError('键盘已断开')
            if keyboards > 1:
                raise ValueError('请只保留一个键盘控制终端')
        if manual or wait:
            return wait
        self.grid = self.reading('/global_costmap/costmap', 0.8)
        if self.grid.header.frame_id != self.frame or self.grid.info.resolution <= 0:
            raise ValueError('全局代价地图坐标或分辨率不符')
        if not self.controller.server_is_ready() or not self.planner.server_is_ready():
            raise ValueError('等待 Nav2 控制器和规划器')
        transform = self.tf.lookup_transform(self.frame, 'base_link', Time())
        if not -0.05 <= self.age(transform.header.stamp) <= 0.30:
            raise ValueError('车体 TF 已超时')
        t = transform.transform
        self.pose = Point(t.translation.x, t.translation.y, yaw(t.rotation))
        return ''

    def stamp_pose(self, point):
        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.pose.position.x, pose.pose.position.y = point.x, point.y
        pose.pose.orientation.z = sin(point.yaw/2)
        pose.pose.orientation.w = cos(point.yaw/2)
        return pose

    def path_msg(self, points):
        msg = RosPath(poses=[self.stamp_pose(p) for p in points])
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def start(self, request, response):
        try:
            if not self.route:
                raise ValueError('启动时请指定 route，或直接使用 RViz 目标')
            self.begin(load_route(self.route, self.mode), self.mode == 'odom')
            response.success, response.message = True, '任务已接收'
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError, TransformException) as exc:
            response.success, response.message = False, str(exc)
        return response

    def goal(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        try:
            values = (p.x, p.y, q.x, q.y, q.z, q.w)
            if (msg.header.frame_id != self.frame or not all(map(isfinite, values)) or
                    max(abs(p.x), abs(p.y)) > 1000 or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > .01):
                raise ValueError(f'请在 {self.frame} 坐标系指定目标和朝向')
            self.begin([Point(p.x, p.y, yaw(q))], False)
        except (ValueError, OSError, TransformException) as exc:
            self.get_logger().warn(str(exc))

    def get_grant(self, manual):
        if self.active:
            raise ValueError('已有任务，请先取消当前任务')
        wait = self.check(manual)
        if wait:
            raise ValueError(wait)
        self.paused = None
        self.cloud_pending = False
        if self.hardware and self.board.flags & 2:
            raise ValueError('上一次控制尚未释放，请等待新的底盘授权号后再试')
        self.grant = self.board.grant if self.hardware else 0

    def start_manual(self, request, response):
        if self.active and self.manual:
            response.message = '键盘控制已申请，无需重复按回车'
            return response
        if self.active:
            self.finish('键盘请求接管')
            wait = '并等待底盘重新授权' if self.hardware else ''
            response.message = f'导航已取消。请确认车已停稳{wait}后再按回车'
            return response
        try:
            self.get_grant(manual=True)
        except ValueError as exc:
            response.message = str(exc)
            return response
        self.active = self.manual = True
        self.phase = 'arming'
        self.started = self.last_key = monotonic()
        self.last_cmd = 0.
        self.velocity = Twist()
        response.success, response.message = True, '已申请键盘控制，等待就绪'
        self.report(response.message)
        return response

    def key_velocity(self, msg):
        if not self.manual or self.phase != 'manual':
            return
        # 握手结束以前的按键和过期的按键不能在新会话中驱动车辆。
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.key_stamp or not -0.05 <= self.age(msg.header.stamp) < .15:
            return
        v = msg.twist
        planar = (v.linear.x, v.linear.y, v.angular.z)
        if msg.header.frame_id != 'base_link' or not all(isfinite(x) for x in planar):
            self.finish('键盘速度或坐标系无效')
            return
        self.key_stamp = stamp
        self.last_key = monotonic()
        if self.paused is not None:
            return
        if self.wait_release:
            # 不采纳暂停前仍按住的按键。先看到一次松手零速，再接受新按键。
            if any(planar):
                return
            self.wait_release = False
        self.last_cmd = self.last_key - max(0., self.age(msg.header.stamp))
        self.velocity = v

    def begin(self, points, local):
        self.get_grant(manual=False)
        self.points = [relative(p, self.pose) for p in points] if local else points
        self.index = 0
        self.origin = self.pose
        self.trail = self.path_msg([])
        self.runs.mkdir(parents=True, exist_ok=True)
        self.log = (self.runs / datetime.now().strftime('%Y%m%d-%H%M%S-%f.csv')).open('x', newline='')
        self.csv = csv.writer(self.log)
        self.csv.writerow(['elapsed_s', 'waypoint', 'x', 'y', 'yaw', 'error_m',
                           'vx', 'vy', 'wz', 'clearance_m', 'state', 'event'])
        self.active = True
        self.phase = 'arming'
        self.started = self.progress_time = monotonic()
        self.progress_pose = self.pose
        self.last_record = self.settled = self.blocked_since = 0.
        self.retry = self.started
        self.detour = False
        self.force_plan = False
        self.join_limit = None
        self.report(f'任务开始，共 {len(points)} 个路点')
        line = [self.origin]
        for point in self.points:
            line.extend(segment(line[-1], point)[1:])
        self.reference.publish(self.path_msg(line))
        poses = [self.stamp_pose(p).pose for p in self.points]
        self.waypoints.publish(PoseArray(header=self.trail.header, poses=poses))
        self.record('start')

    def record(self, event=''):
        a = self.points[self.index-1] if self.index else self.origin
        b, p = self.points[self.index], self.pose
        error = line_error(p, a, b)
        # 进入途经点半径就切换目标，此时车体仍可能位于上一段参考线上。
        if self.index and a.kind == 'pass' and distance(p, a) <= .20:
            previous = self.points[self.index-2] if self.index > 1 else self.origin
            error = min(error, line_error(p, previous, a))
        phase = 'detour' if self.detour else self.phase
        v = self.odom.twist.twist
        self.csv.writerow([round(monotonic()-self.started, 3), self.index+1, p.x, p.y, p.yaw, error,
                           v.linear.x, v.linear.y, v.angular.z, self.clearance, phase, event])
        if event:
            self.log.flush()

    def cancel(self, request, response):
        self.finish('人工取消')
        response.success, response.message = True, '已停止任务'
        return response

    def interrupt(self):
        self.ticket += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.last_cmd = 0.
        self.phase = 'waiting'

    def finish(self, reason):
        if not self.active:
            return
        self.active = False
        self.limited.publish(Twist())
        if self.hardware:
            self.grant_pub.publish(UInt16(data=0))
        self.interrupt()
        if self.manual:
            self.manual = False
            self.report('键盘控制结束，' + reason)
            return
        self.record(reason)
        self.log.close()
        count = self.index + int(reason == '完成')
        self.report(f'{reason}，用时 {monotonic()-self.started:.2f} s，通过 {count}/{len(self.points)}')

    def control(self, msg):
        if self.active and self.phase == 'following':
            if not all(isfinite(v) for v in (msg.linear.x, msg.linear.y, msg.angular.z)):
                self.finish('控制器输出非法速度')
                return
            self.velocity = msg
            self.last_cmd = monotonic()

    def free(self, point):
        info = self.grid.info
        x = floor((point.x-info.origin.position.x)/info.resolution)
        y = floor((point.y-info.origin.position.y)/info.resolution)
        if not (0 <= x < info.width and 0 <= y < info.height):
            return False
        return 0 <= self.grid.data[y*info.width+x] < 99

    def dispatch(self, client, goal, phase, done):
        self.ticket += 1
        current = self.ticket
        self.phase = phase
        self.sent_at = monotonic()

        def complete(future):
            if current != self.ticket:
                return
            self.goal_handle = None
            result = future.result()
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                done(result.result)
            else:
                self.wait_for_path()

        def accepted(future):
            handle = future.result()
            if current != self.ticket:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.wait_for_path()
                return
            self.goal_handle = handle
            if phase == 'sending':
                self.phase = 'following'
            handle.get_result_async().add_done_callback(complete)

        client.send_goal_async(goal).add_done_callback(accepted)

    def wait_for_path(self):
        if self.phase == 'planning' and self.mode != 'prior':
            # 远处的已知格也可能被未知区域隔断。规划失败时缩短下一次探查距离。
            self.join_limit = self.plan_index // 2 if self.plan_index > 12 else None
        self.interrupt()
        self.force_plan = True
        self.retry = monotonic()+0.5

    def follow(self, points):
        self.join_limit = None
        self.tracking = points
        self.cursor = 0
        self.blocked_since = 0.
        self.last_cmd = 0.
        path = self.path_msg(points)
        self.path.publish(path)
        self.dispatch(self.controller,
                      FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='goal'),
                      'sending', lambda result: self.wait_for_path())

    def prepare(self):
        target = self.points[self.index]
        direct = segment(self.pose, target)
        blocked = next((i for i, p in enumerate(direct[1:], 1) if not self.free(p)), None)
        if len(self.points) > 1 and blocked is None and not self.force_plan:
            self.detour = False
            self.follow(self.extend(direct))
            return
        # 先找受阻段后的回接点。规划终点最多为下一必经点，不允许直接规划到更远路点。
        join = len(direct)-1
        if blocked is not None and len(self.points) > 1:
            for i in range(blocked+4, len(direct)-3):
                if all(self.free(p) for p in direct[i:i+5]):
                    join = i
                    break
        if self.join_limit is not None:
            join = min(self.join_limit, join)
        if not self.free(direct[join]):
            if self.mode == 'prior':
                self.wait_for_path()
                return
            # 无先验地图时只选已知栅格，每次重新用 Smac 验证连通性。
            join = next((i for i in range(min(60, join), 5, -1)
                         if all(self.free(p) for p in direct[i-3:i+1])), 0)
            if not join:
                self.wait_for_path()
                return
        self.plan_index = join
        self.detour = blocked is not None or self.force_plan
        goal = ComputePathToPose.Goal(goal=self.stamp_pose(direct[join]), planner_id='GridBased')

        def planned(result):
            path = [Point(p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation))
                    for p in result.path.poses]
            if not path:
                self.wait_for_path()
                return
            path[-1] = direct[join]
            self.rejoin = path[-1]
            if len(path) == 1:
                path.insert(0, self.pose)
            for p in direct[join+1:]:
                if not self.free(p):
                    break
                path.append(p)
            # 错过拐点或暂停后先回到当前必经点，避免控制器沿后续路段再次切弯。
            self.follow(self.extend(path) if path[-1] is target and not self.force_plan else path)
        self.dispatch(self.planner, goal, 'planning', planned)

    def extend(self, path):
        # 仅连续串联到下一停车点。必经点通过与否始终由实测位姿判定。
        for i in range(self.index, len(self.points)-1):
            if self.points[i].kind == 'stop':
                break
            # Nav2 会直接检查路径终点。闭合路线先走完前面的必经点，再下发返回段。
            if distance(self.pose, self.points[i+1]) <= .20:
                break
            extra = segment(self.points[i], self.points[i+1])[1:]
            if not all(self.free(p) for p in extra):
                break
            path.extend(extra)
        return path

    def reached(self, now):
        goal = self.points[self.index]
        if goal.kind == 'pass':
            if distance(self.pose, goal) > .20:
                return False
        else:
            error = abs((self.pose.yaw-goal.yaw+pi) % (2*pi)-pi)
            if distance(self.pose, goal) > .10 or error > pi/36:
                self.settled = 0.
                return False
            if self.phase != 'settling':
                self.interrupt()
                self.phase = 'settling'
            twist = self.odom.twist.twist
            if hypot(twist.linear.x, twist.linear.y) > .035 or abs(twist.angular.z) > .06:
                self.settled = 0.
            elif not self.settled:
                self.settled = now
            if not self.settled or now-self.settled < .25:
                return True
        self.record(goal.kind)
        self.report(f'已通过第 {self.index+1} 个路点')
        if self.index+1 == len(self.points):
            self.finish('完成')
            return True
        self.index += 1
        self.join_limit = None
        self.force_plan = False
        self.detour = False
        self.progress_time = now
        self.settled = 0.
        if self.phase != 'following' or self.tracking[-1] is goal:
            self.interrupt()
            self.retry = now
        return False

    def track(self, now):
        # 只在当前进度附近找最近点，防止交叉路线跳段。
        pts = self.tracking
        self.cursor = min(range(self.cursor, min(len(pts), self.cursor+15)),
                          key=lambda i: distance(self.pose, pts[i]))
        target = self.points[self.index]
        if self.detour and distance(self.pose, self.rejoin) < 0.20:
            self.detour = False
            self.record('rejoin')
        if (target.kind == 'pass' and any(p is target for p in pts[:self.cursor]) and
                distance(self.pose, target) > .20):
            self.wait_for_path()
            return Twist()
        if any(not self.free(p) for p in pts[self.cursor:self.cursor+22]):
            self.blocked_since = self.blocked_since or now
            if now-self.blocked_since > .5:
                self.wait_for_path()
            return Twist()
        self.blocked_since = 0.
        if now-self.last_cmd > .15:
            if now-max(self.sent_at, self.last_cmd) > 1.:
                self.finish('控制器速度断流')
            return Twist()
        limit = self.speed
        d = distance(self.pose, target)
        if target.kind == 'stop':
            limit = min(limit, max(.06, d*0.8))
        elif d < .45:
            after = self.points[self.index+1]
            before = self.points[self.index-1] if self.index else self.origin
            dot = (after.x-target.x)*(target.x-before.x)+(after.y-target.y)*(target.y-before.y)
            if dot < .92*distance(before, target)*distance(target, after):
                limit = self.corner
        return self.limit_velocity(limit, self.max_w)

    def limit_velocity(self, limit, yaw_limit):
        v = self.velocity
        scale = max(1., hypot(v.linear.x, v.linear.y)/limit, abs(v.angular.z)/yaw_limit)
        result = Twist()
        result.linear.x, result.linear.y = v.linear.x/scale, v.linear.y/scale
        result.angular.z = v.angular.z/scale
        return result

    def publish_manual(self, cmd):
        previous = self.guard.reason
        self.limited.publish(self.guard.limit(cmd))
        if previous != self.guard.reason:
            self.report(self.guard.reason or '近场限速解除')

    def tick(self):
        if not self.active:
            return
        try:
            wait = self.check(self.manual)
        except (ValueError, TransformException) as exc:
            self.finish(str(exc))
            return
        now = monotonic()
        cmd = Twist()
        if self.manual and self.phase == 'manual' and now-self.last_key > .25:
            self.finish('键盘输入断开')
            return
        first_lag = wait == WAIT_CLOUD and not self.cloud_pending
        self.cloud_pending = wait == WAIT_CLOUD
        if first_lag and self.paused is None:
            # 两个话题可能交换到达次序。这一拍只发零速，不取消路径或要求重新按键。
            self.velocity = Twist()
        elif wait:
            self.pause(wait)
            if now - self.paused >= .30:
                self.finish('感知恢复超时，' + wait)
                return
        elif self.paused is not None:
            self.paused = None
            self.key_stamp = self.get_clock().now().nanoseconds
            self.wait_release = self.manual
            self.last_cmd = 0.
            self.report('感知恢复，等待新按键' if self.manual else '感知恢复，重新规划')
        if self.hardware:
            if self.board.grant != self.grant or (self.phase != 'arming' and not self.board.ready):
                self.finish('底盘授权已失效')
                return
            self.grant_pub.publish(UInt16(data=self.grant))
            if not self.board.ready:
                self.limited.publish(cmd)
                if now-self.started >= .6:
                    self.finish('零速握手未确认')
                return
        if wait:
            self.limited.publish(cmd)
            return
        if self.manual:
            if self.phase == 'arming':
                self.phase = 'manual'
                self.key_stamp = self.get_clock().now().nanoseconds
                self.last_key = now
                self.wait_release = True
                self.report('键盘已就绪' + ('' if self.hardware else '，USB 已关闭'))
            if now-self.last_cmd < .15:
                cmd = self.limit_velocity(self.keyboard_speed, self.keyboard_w)
            self.publish_manual(cmd)
            return
        if now-self.last_record >= .10:
            self.last_record = now
            self.record()
            self.trail.poses.append(self.stamp_pose(self.pose))
            self.trail.header.stamp = self.get_clock().now().to_msg()
            self.actual.publish(self.trail)
        if distance(self.pose, self.progress_pose) > .08 or abs(self.pose.yaw-self.progress_pose.yaw) > .15:
            self.progress_pose, self.progress_time = self.pose, now
        if now-self.progress_time > 15.:
            self.finish('持续堵塞或无进展')
            return
        if not self.reached(now):
            if self.phase in ('arming', 'settling', 'waiting') and now >= self.retry:
                self.prepare()
            elif self.phase == 'following':
                cmd = self.track(now)
            elif self.phase in ('sending', 'planning') and now-self.sent_at > 2.:
                self.wait_for_path()
        if self.active:
            # MPPI 已按代价地图避障，导航速度只再经过独立贴身停车检查。
            self.limited.publish(cmd)


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.active and rclpy.ok():
            node.finish('节点退出')
        if node.log and not node.log.closed:
            node.log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
