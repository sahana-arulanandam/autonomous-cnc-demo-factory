"""Cell layout helpers (pure Python, no ROS): loads config/cell_layout.yaml."""
import math

import yaml


class Layout:
    def __init__(self, path):
        with open(path) as f:
            self.d = yaml.safe_load(f)
        m = self.d['machine']
        self.home = m['spindle_home_world']
        self.sign = m['axis_sign']
        self.g54_nominal_mm = m['g54_nominal_mm']
        self.stock_mm = m['stock_size_mm']
        self.tools_true = {int(k): v for k, v in m['tools_true'].items()}
        self.cutting_tools = [int(t) for t in m['cutting_tools']]
        self.stations = self.d['stations']
        self.loc = self.d['locations']
        self.location_station = self.d['location_station']

    def machine_mm_to_world(self, p_mm):
        return [self.home[i] + self.sign[i] * p_mm[i] / 1000.0 for i in range(3)]

    def stock_center_machine_mm(self, err_mm=(0.0, 0.0, 0.0)):
        """True stock centre (x, y) and top z in machine coords (zero-length-tool reference)."""
        g = self.g54_nominal_mm
        return [g[0] + self.stock_mm[0] / 2 + err_mm[0], g[1] + self.stock_mm[1] / 2 + err_mm[1], g[2] + err_mm[2]]

    def fixture_world_pose(self, err_mm=(0.0, 0.0, 0.0)):
        c = self.stock_center_machine_mm(err_mm)
        w = self.machine_mm_to_world(c)
        w[2] -= self.stock_mm[2] / 2000.0       # model origin = box centre
        return w + [0.0]

    def station_pose(self, station, kind='dock'):
        s = self.stations[station]
        return s.get(kind) or s['staging']


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
