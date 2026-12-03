"""All simulated-world nodes in ONE process (RAM budget): follower, machine I/O, parts, faults."""
import traceback

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from cell_sim.fault_injector import FaultInjector
from cell_sim.layout import Layout
from cell_sim.machine_nodes import CncFollower, MachineIoSim
from cell_sim.part_world import PartWorld


def main(args=None):
    rclpy.init(args=args)
    cfg = rclpy.create_node('cell_sim_config')
    layout = Layout(cfg.declare_parameter('layout_file', '').value)
    cfg.destroy_node()
    nodes = [CncFollower(layout), MachineIoSim(layout), PartWorld(layout), FaultInjector(layout)]
    ex = MultiThreadedExecutor(num_threads=4)
    for n in nodes:
        ex.add_node(n)
    log = nodes[0].get_logger()
    try:
        while rclpy.ok():
            try:
                ex.spin()
            except (KeyboardInterrupt, ExternalShutdownException):
                break
            except Exception:  # noqa: BLE001
                # A bug in one simulated device must not silently take the whole world down (J-019).
                log.error('cell_sim callback raised, world keeps running:\n' + traceback.format_exc())
    finally:
        for n in nodes:
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
