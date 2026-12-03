"""inspection_station: SIMULATED gauge (not optical metrology).

Measured value = TRUE machined geometry (part_world: derived from the toolpath LinuxCNC executed and the
true tool radius) + seeded gauge noise + injected measurement bias. Injected 'measurement_invalid'
marks the measurement untrustworthy. Produces the structured report required by the spec.
"""
import json
import os
import random
import time

from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import String

from cell_interfaces.action import Inspect
from cell_interfaces.srv import GetPartTruth
from cell_sim.machine_nodes import LATCHED


def wait(fut, timeout):
    import threading
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    return fut.result() if ev.wait(timeout) else None


class InspectionStation(Node):
    def __init__(self, _layout=None):
        super().__init__('inspection_station')
        p = self.declare_parameter
        self.cycle = float(p('gauge_cycle_s', 3.0).value)
        self.noise = float(p('noise_mm', 0.003).value)
        self.rng = random.Random(int(p('seed', 11).value))
        self.report_dir = p('report_dir', '/root/cnc_demo/reports/inspection').value
        self.features = list(p('features', ['width_x_mm']).value)
        self.nominal = [float(v) for v in p('nominal', [40.0]).value]
        self.tol = [float(v) for v in p('tolerance', [0.05]).value]
        self.faults = {}
        cb = ReentrantCallbackGroup()
        self.create_subscription(String, '/sim/fault_plan',
                                 lambda m: setattr(self, 'faults', json.loads(m.data).get('faults') or {}), LATCHED)
        self.truth = self.create_client(GetPartTruth, '/sim/get_part_truth', callback_group=cb)
        ActionServer(self, Inspect, '/inspection/inspect', self._exec, callback_group=cb)

    def _exec(self, gh):
        res = Inspect.Result()
        gh.publish_feedback(Inspect.Feedback(phase='MEASURING'))
        r = wait(self.truth.call_async(GetPartTruth.Request(location='inspection')), 5.0) \
            if self.truth.wait_for_service(timeout_sec=3.0) else None
        if r is None or not r.present:
            res.code, res.message = 'NO_PART', 'no part at the inspection station'
            gh.abort()
            return res
        time.sleep(self.cycle)
        truth = json.loads(r.truth_json)
        geo = truth.get('geometry')
        bias = float(self.faults.get('measurement_bias_mm', 0.0))
        valid, reason = True, ''
        if geo is None:
            valid, reason = False, 'no machined features found on part'
        if self.faults.get('measurement_invalid'):
            valid, reason = False, 'SIM FAULT: gauge reading flagged unreliable (probe tip contamination)'
        rows, passed = [], True
        for name, nom, tol in zip(self.features, self.nominal, self.tol):
            meas = None
            if geo is not None:
                meas = geo[name] + self.rng.gauss(0.0, self.noise) + (bias if name in ('width_x_mm', 'length_y_mm') else 0.0)
            dev = None if meas is None else meas - nom
            ok = dev is not None and abs(dev) <= tol
            passed = passed and ok
            rows.append({'feature': name, 'nominal': nom, 'measured': None if meas is None else round(meas, 4),
                         'deviation': None if dev is None else round(dev, 4), 'tolerance': tol, 'pass': ok})
        report = {
            'job_id': gh.request.job_id, 'part_id': r.part_id, 'timestamp': time.time(),
            'timestamp_iso': time.strftime('%Y-%m-%dT%H:%M:%S'), 'valid': valid, 'invalid_reason': reason,
            'passed': bool(valid and passed), 'features': rows,
            'measurement_model': 'SIMULATED gauge: true machined geometry (from LinuxCNC-executed toolpath) '
                                 f'+ N(0,{self.noise} mm) + injected bias {bias} mm. Not real metrology.',
        }
        os.makedirs(self.report_dir, exist_ok=True)
        path = os.path.join(self.report_dir, f"{gh.request.job_id}_{r.part_id}.json")
        with open(path, 'w') as f:
            json.dump(report, f, indent=1)
        res.success, res.valid, res.passed = True, valid, report['passed']
        res.part_id, res.report_json = r.part_id, json.dumps(report)
        res.code = 'OK' if valid else 'MEASUREMENT_INVALID'
        res.message = f"{r.part_id}: {'PASS' if res.passed else 'FAIL'}{'' if valid else ' (INVALID: ' + reason + ')'}; {path}"
        self.get_logger().info(res.message)
        gh.succeed()
        return res
