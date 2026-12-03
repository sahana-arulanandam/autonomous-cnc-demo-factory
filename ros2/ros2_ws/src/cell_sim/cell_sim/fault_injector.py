"""fault_injector: SIMULATION-ONLY deterministic external events, driven by /sim/fault_plan.

The orchestrator publishes the job's fault plan (from the job spec) at job start. This node then
creates the *world* condition; it never tells the orchestrator what happened. Detection and
recovery are the cell's job.
  program_abort_at_s : an external abort (like an operator pressing Abort) N s into the job program
  estop_at_s         : the external e-stop button is pressed N s into the job program
  nav_block          : {station, count} a physical barrier blocks the route for `count` nav attempts
(door_jam lives in machine_io_sim, probe_miss / placement / tool wear in part_world,
 measurement errors in the inspection model.)
"""
import json
import time

from geometry_msgs.msg import Pose
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from cell_interfaces.msg import AmrState
from cnc_interfaces.msg import ProgramState

from cell_sim.machine_nodes import LATCHED


class FaultInjector(Node):
    def __init__(self, layout):
        super().__init__('fault_injector')
        self.barrier = layout.d['nav_fault_barrier']
        self.faults, self.job_id, self.program = {}, None, None
        self.run_start = {}
        self.fired = set()
        self.block_station = None
        self.block_remaining = 0
        self.barrier_active = False
        self.block_attempt = None
        cb = ReentrantCallbackGroup()
        self.create_subscription(String, '/sim/fault_plan', self._on_plan, LATCHED)
        self.create_subscription(ProgramState, '/cnc/program_state', self._on_program, 10)
        self.create_subscription(AmrState, '/amr/state', self._on_amr, 10)
        self.abort_cli = self.create_client(Trigger, '/cnc/abort', callback_group=cb)
        self.estop_cli = self.create_client(SetBool, '/cnc/sim/set_ext_estop', callback_group=cb)
        self.pose_cli = self.create_client(SetEntityPose, '/world/cell/set_pose', callback_group=cb)
        self.create_timer(0.1, self._tick, callback_group=cb)

    def _on_plan(self, m):
        plan = json.loads(m.data)
        if plan.get('job_id') == self.job_id:
            return
        self.job_id, self.program = plan.get('job_id'), plan.get('machining_program')
        self.faults = plan.get('faults') or {}
        self.fired.clear()
        self.run_start.clear()
        nb = self.faults.get('nav_block') or {}
        self.block_station, self.block_remaining = nb.get('station'), int(nb.get('count', 0))
        if self.barrier_active:
            self._move_barrier(False)
        if self.faults:
            self.get_logger().warning(f'SIM FAULT PLAN for job {self.job_id}: {json.dumps(self.faults)}')

    def _on_program(self, m):
        if m.state == 'RUNNING' and self.program and m.program == self.program and m.run_id not in self.run_start:
            self.run_start[m.run_id] = time.monotonic()

    def _tick(self):
        for rid, t0 in list(self.run_start.items()):
            el = time.monotonic() - t0
            if 'program_abort_at_s' in self.faults and el >= float(self.faults['program_abort_at_s']) \
                    and 'abort' not in self.fired:
                self.fired.add('abort')
                self.get_logger().warning(f'SIM FAULT: external program abort at {el:.1f} s (run {rid})')
                self.abort_cli.call_async(Trigger.Request())
            if 'estop_at_s' in self.faults and el >= float(self.faults['estop_at_s']) and 'estop' not in self.fired:
                self.fired.add('estop')
                self.get_logger().warning(f'SIM FAULT: external E-STOP button pressed at {el:.1f} s (run {rid})')
                self.estop_cli.call_async(SetBool.Request(data=True))

    def _on_amr(self, m):
        navigating = m.state == 'NAVIGATING'
        if navigating and m.target == self.block_station and self.block_remaining > 0:
            if not self.barrier_active:
                self._move_barrier(True)
            self.block_attempt = m.nav_attempt
        elif not navigating and self.barrier_active and self.block_attempt == m.nav_attempt:
            self.block_remaining -= 1
            self.block_attempt = None
            self.get_logger().warning(f'SIM FAULT: navigation attempt ended at barrier; '
                                      f'{self.block_remaining} blocked attempt(s) left')
            if self.block_remaining <= 0:
                self._move_barrier(False)

    def _move_barrier(self, active):
        x, y, z = self.barrier['active_pose' if active else 'parked_pose']
        req = SetEntityPose.Request()
        req.entity = Entity(name='barrier', type=Entity.MODEL)
        req.pose = Pose()
        req.pose.position.x, req.pose.position.y, req.pose.position.z = float(x), float(y), float(z)
        req.pose.orientation.w = 1.0
        self.pose_cli.call_async(req)
        self.barrier_active = active
        self.get_logger().warning(f"SIM FAULT: route barrier {'PLACED at x=%.1f' % x if active else 'removed'}")
