"""amr_server: AMR capabilities as actions. It never sequences the cell workflow.

  /amr/navigate_to_station  Nav2 NavigateToPose to the station's staging pose (+ timeout, result codes)
  /amr/dock                 straight-line approach staging -> dock pose on odometry, then pose verification
  /amr/undock               reverse to staging
  /amr/transfer_part        kinematic loader slide + part transfer, with interlocks
                            (docked at the right station; at the CNC: door open AND chuck released sensors)
  /amr/state                AmrState (5 Hz + on change)
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from cell_interfaces.action import Dock, NavigateToStation, TransferPart, Undock
from cell_interfaces.msg import AmrState
from cell_interfaces.srv import MovePart
from cnc_interfaces.msg import IoState

from cell_sim.layout import Layout, quat_from_yaw, yaw_from_quat


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def wait(fut, timeout):
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    return fut.result() if ev.wait(timeout) else None


class AmrServer(Node):
    def __init__(self):
        super().__init__('amr_server')
        p = self.declare_parameter
        self.L = Layout(p('layout_file', '').value)
        self.nav_timeout = float(p('nav_timeout_s', 90.0).value)
        self.staging_tol = float(p('staging_tolerance_m', 0.3).value)
        self.dock_timeout = float(p('dock_timeout_s', 30.0).value)
        self.dock_pos_tol = float(p('dock_position_tolerance_m', 0.03).value)
        self.dock_yaw_tol = float(p('dock_yaw_tolerance_rad', 0.05).value)
        self.dock_speed = float(p('dock_speed_m_s', 0.15).value)
        self.loader_timeout = float(p('loader_timeout_s', 8.0).value)
        self.reach = {s: float(p(f'loader_reach_m.{s}', 0.6).value) for s in ('rack', 'cnc', 'inspection', 'output')}

        self.pose = None
        self.loader_q = None
        self.io = None
        self.state = AmrState(state='IDLE')
        self.busy = threading.Lock()
        cb = ReentrantCallbackGroup()
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(JointState, '/cell/amr/joint_states', self._on_joints, 10)
        self.create_subscription(IoState, '/cnc/io_state', lambda m: setattr(self, 'io', m), 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.loader_pub = self.create_publisher(Float64, '/cell/amr/loader_cmd', 10)
        self.state_pub = self.create_publisher(AmrState, '/amr/state', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.move_part = self.create_client(MovePart, '/sim/move_part', callback_group=cb)
        kw = dict(goal_callback=self._goal_cb, cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=cb)
        for typ, name, fn in ((NavigateToStation, '/amr/navigate_to_station', self._exec_nav),
                              (Dock, '/amr/dock', self._exec_dock), (Undock, '/amr/undock', self._exec_undock),
                              (TransferPart, '/amr/transfer_part', self._exec_transfer)):
            ActionServer(self, typ, name, self._guard(fn, typ.Result), **kw)
        self.create_timer(0.2, self._publish_state, callback_group=cb)

    # ---------------------------------------------------------------- state
    def _on_odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def _on_joints(self, m):
        if 'loader_joint' in m.name:
            self.loader_q = m.position[m.name.index('loader_joint')]

    def _set(self, **kw):
        for k, v in kw.items():
            setattr(self.state, k, v)
        self._publish_state()

    def _publish_state(self):
        s = self.state
        s.header.stamp = self.get_clock().now().to_msg()
        if self.pose:
            s.x, s.y, s.yaw = self.pose
        self.state_pub.publish(s)

    def _goal_cb(self, _goal):
        # one AMR capability at a time (the robot can't navigate and dock at once)
        if not self.busy.acquire(blocking=False):
            self.get_logger().warning('rejecting AMR goal: another AMR action is active')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _done(self, gh, result, code, msg, **kw):
        try:
            result.success = code == 'OK'
            result.code, result.message = code, msg
            for k, v in kw.items():
                setattr(result, k, v)
            if gh.is_active:
                if result.success:
                    gh.succeed()
                elif code == 'CANCELED' and gh.is_cancel_requested:
                    gh.canceled()
                else:
                    gh.abort()
            self._set(state='IDLE' if result.success else 'FAILED', last_result=code)
            # one logging call per severity: rclpy pins severity per call site (J-015, J-018)
            if result.success:
                self.get_logger().info(f'{type(result).__name__}: {code} {msg}')
            else:
                self.get_logger().error(f'{type(result).__name__}: {code} {msg}')
        finally:
            if self.busy.locked():
                self.busy.release()
        return result

    def _guard(self, fn, result_cls):
        """Any exception still produces a result and releases the busy lock."""
        def run(gh):
            try:
                if self.pose is None:
                    return self._done(gh, result_cls(), 'NO_ODOMETRY', 'no /odom received yet')
                return fn(gh)
            except Exception as e:  # noqa: BLE001
                self._stop()
                self.get_logger().error(f'{fn.__name__} crashed: {type(e).__name__}: {e}')
                return self._done(gh, result_cls(), 'INTERNAL_ERROR', f'{type(e).__name__}: {e}')
        return run

    def _stop(self):
        self.cmd.publish(Twist())

    # ----------------------------------------------------------- navigation
    def _exec_nav(self, gh):
        g, res = gh.request, NavigateToStation.Result()
        t0 = time.monotonic()
        if g.station not in self.L.stations:
            return self._done(gh, res, 'UNKNOWN_STATION', g.station)
        if self.state.docked_at:
            return self._done(gh, res, 'STILL_DOCKED', f'undock from {self.state.docked_at} first')
        if not self.nav.wait_for_server(timeout_sec=5.0):
            return self._done(gh, res, 'NAV2_UNAVAILABLE', 'navigate_to_pose server not available')
        x, y, yaw = self.L.station_pose(g.station, 'staging')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        q = quat_from_yaw(yaw)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = q[2], q[3]
        timeout = g.timeout_s if g.timeout_s > 0 else self.nav_timeout
        self._set(state='NAVIGATING', target=g.station, nav_attempt=self.state.nav_attempt + 1)
        fb = NavigateToStation.Feedback()

        def on_fb(m):
            fb.distance_remaining_m = float(m.feedback.distance_remaining)
            fb.elapsed_s = time.monotonic() - t0
            gh.publish_feedback(fb)

        nav_gh = wait(self.nav.send_goal_async(goal, feedback_callback=on_fb), 10.0)
        if nav_gh is None or not nav_gh.accepted:
            return self._done(gh, res, 'NAV_FAILED', 'Nav2 rejected the goal', duration_s=time.monotonic() - t0)
        rfut = nav_gh.get_result_async()
        while not rfut.done():
            if gh.is_cancel_requested:
                wait(nav_gh.cancel_goal_async(), 5.0)
                self._stop()
                return self._done(gh, res, 'CANCELED', 'canceled by client', duration_s=time.monotonic() - t0)
            if time.monotonic() - t0 > timeout:
                wait(nav_gh.cancel_goal_async(), 5.0)
                self._stop()
                return self._done(gh, res, 'TIMEOUT', f'no arrival within {timeout:.0f} s',
                                  duration_s=time.monotonic() - t0)
            time.sleep(0.1)
        r = rfut.result()
        dt = time.monotonic() - t0
        if r.status == 4:   # GoalStatus.STATUS_SUCCEEDED
            return self._done(gh, res, 'OK', f'at {g.station} staging', duration_s=dt)
        err = getattr(r.result, 'error_code', 0)
        return self._done(gh, res, 'NAV_FAILED', f'Nav2 status {r.status}, error_code {err}', duration_s=dt)

    # -------------------------------------------------------- dock / undock
    def _drive_to(self, gh, target_xy, final_yaw, reverse, timeout, fb_cls):
        """Simple P-controller on odometry. Returns None on success, else an error code."""
        t0 = time.monotonic()
        fb = fb_cls()
        while True:
            if gh.is_cancel_requested:
                self._stop()
                return 'CANCELED'
            if time.monotonic() - t0 > timeout:
                self._stop()
                return 'TIMEOUT'
            x, y, yaw = self.pose
            dx, dy = target_xy[0] - x, target_xy[1] - y
            d = math.hypot(dx, dy)
            fb.distance_remaining_m = d
            gh.publish_feedback(fb)
            t = Twist()
            if d > 0.01:
                bearing = math.atan2(dy, dx)
                heading = wrap(bearing - (yaw + (math.pi if reverse else 0.0)))
                if abs(heading) > 0.35 and d > 0.05:
                    t.angular.z = max(-0.6, min(0.6, 1.5 * heading))
                else:
                    v = max(0.04, min(self.dock_speed, 0.8 * d))
                    t.linear.x = -v if reverse else v
                    t.angular.z = max(-0.4, min(0.4, 1.5 * heading)) if d > 0.05 else 0.0
            else:
                e = wrap(final_yaw - yaw)
                if abs(e) < 0.01:
                    self._stop()
                    return None
                t.angular.z = max(-0.4, min(0.4, 1.5 * e)) if abs(e) > 0.05 else math.copysign(0.05, e)
            self.cmd.publish(t)
            time.sleep(0.05)

    def _exec_dock(self, gh):
        g, res = gh.request, Dock.Result()
        if g.station not in self.L.stations or 'dock' not in self.L.stations[g.station]:
            return self._done(gh, res, 'UNKNOWN_STATION', g.station)
        sx, sy, _ = self.L.station_pose(g.station, 'staging')
        dx, dy, dyaw = self.L.station_pose(g.station, 'dock')
        x, y, _ = self.pose
        if math.hypot(sx - x, sy - y) > self.staging_tol:
            return self._done(gh, res, 'NOT_AT_STAGING', f'{math.hypot(sx - x, sy - y):.2f} m from staging')
        self._set(state='DOCKING', target=g.station)
        err = self._drive_to(gh, (dx, dy), dyaw, False, self.dock_timeout, Dock.Feedback)
        x, y, yaw = self.pose
        pe, ye = math.hypot(dx - x, dy - y), abs(wrap(dyaw - yaw))
        if err:
            return self._done(gh, res, err, f'dock to {g.station} interrupted', position_error_m=pe, yaw_error_rad=ye)
        if pe > self.dock_pos_tol or ye > self.dock_yaw_tol:
            return self._done(gh, res, 'POSE_OUT_OF_TOLERANCE', f'error {pe * 1000:.0f} mm / {math.degrees(ye):.1f} deg',
                              position_error_m=pe, yaw_error_rad=ye)
        self.state.docked_at = g.station
        return self._done(gh, res, 'OK', f'docked at {g.station}: {pe * 1000:.1f} mm, {math.degrees(ye):.2f} deg',
                          position_error_m=pe, yaw_error_rad=ye)

    def _exec_undock(self, gh):
        res = Undock.Result()
        st = self.state.docked_at
        if not st:
            return self._done(gh, res, 'NOT_DOCKED', 'not docked')
        if self.loader_q is not None and self.loader_q > 0.02:
            return self._done(gh, res, 'INTERLOCK', 'loader not retracted')
        sx, sy, syaw = self.L.station_pose(st, 'staging')
        self._set(state='UNDOCKING', target=st)
        err = self._drive_to(gh, (sx, sy), syaw, True, self.dock_timeout, Undock.Feedback)
        if err:
            return self._done(gh, res, err, f'undock from {st} interrupted')
        self.state.docked_at = ''
        return self._done(gh, res, 'OK', f'undocked from {st}')

    # ---------------------------------------------------------------- loader
    def _io_in(self, name):
        return self.io is not None and bool(self.io.input_values[self.io.input_names.index(name)])

    def _loader_to(self, q):
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.loader_timeout:
            self.loader_pub.publish(Float64(data=q))
            if self.loader_q is not None and abs(self.loader_q - q) < 0.02:
                return True
            time.sleep(0.05)
        return False

    def _exec_transfer(self, gh):
        g, res = gh.request, TransferPart.Result()
        ends = [g.from_location, g.to_location]
        if 'amr' not in ends or g.from_location == g.to_location:
            return self._done(gh, res, 'INVALID', 'one end of a transfer must be the AMR')
        other = g.to_location if g.from_location == 'amr' else g.from_location
        station = self.L.location_station.get(other)
        if station is None:
            return self._done(gh, res, 'INVALID', f'unknown location {other}')
        if self.state.docked_at != station:
            return self._done(gh, res, 'NOT_DOCKED', f'must be docked at {station} (docked at {self.state.docked_at!r})')
        if other == 'fixture' and not (self._io_in('door_is_open') and self._io_in('chuck_released')):
            return self._done(gh, res, 'INTERLOCK', 'CNC door not open or chuck not released (sensor interlock)')
        self._set(state='TRANSFERRING', target=station)
        fb = TransferPart.Feedback(phase='EXTENDING')
        gh.publish_feedback(fb)
        if not self._loader_to(self.reach[station]):
            self._loader_to(0.0)
            return self._done(gh, res, 'LOADER_TIMEOUT', 'loader did not reach extended position')
        fb.phase = 'TRANSFERRING'
        gh.publish_feedback(fb)
        r = None
        if self.move_part.wait_for_service(timeout_sec=3.0):
            r = wait(self.move_part.call_async(MovePart.Request(from_location=g.from_location,
                                                                to_location=g.to_location)), 10.0)
        fb.phase = 'RETRACTING'
        gh.publish_feedback(fb)
        retracted = self._loader_to(0.0)
        if r is None:
            return self._done(gh, res, 'LOADER_TIMEOUT', 'world did not answer the transfer')
        if not r.success:
            return self._done(gh, res, r.code, r.message, part_id=r.part_id)
        if not retracted:
            return self._done(gh, res, 'LOADER_TIMEOUT', 'loader did not retract', part_id=r.part_id)
        return self._done(gh, res, 'OK', r.message, part_id=r.part_id)


def main(args=None):
    rclpy.init(args=args)
    node = AmrServer()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
