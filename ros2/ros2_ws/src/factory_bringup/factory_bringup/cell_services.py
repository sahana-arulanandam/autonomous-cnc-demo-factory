"""Capability nodes that are cheap but numerous, in ONE process (RAM budget, ~85 MB per rclpy process):
camera_model + offset_node (workpiece_perception), inspection_station + feedback_controller (inspection_system).
Each node keeps its own name, parameters and interfaces; only the process is shared."""
import traceback

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from cell_sim.layout import Layout
from inspection_system.feedback_controller import FeedbackController
from inspection_system.inspection_station import InspectionStation
from workpiece_perception.camera_model import CameraModel
from workpiece_perception.offset_node import OffsetNode


def main(args=None):
    rclpy.init(args=args)
    cfg = rclpy.create_node('cell_services_config')
    layout = Layout(cfg.declare_parameter('layout_file', '').value)
    cfg.destroy_node()
    nodes = [CameraModel(layout), OffsetNode(layout), InspectionStation(layout), FeedbackController(layout)]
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
                log.error('cell_services callback raised, process keeps running:\n' + traceback.format_exc())
    finally:
        for n in nodes:
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
