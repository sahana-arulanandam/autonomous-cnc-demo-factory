"""UNIT tier. Uses a MOCK gateway (stdlib HTTP server); no LinuxCNC, no ROS graph.

The status fixture (tests/fixtures/status_snapshot_real.json) was captured from the
real gateway on 2026-12-01; it is recorded data, not live integration.
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from cnc_bridge import convert
from cnc_bridge.gateway_client import GatewayClient, GatewayError, GatewayUnreachable

FIXTURE = os.path.join(os.path.dirname(__file__), '..', 'fixtures', 'status_snapshot_real.json')


class MockGatewayHandler(BaseHTTPRequestHandler):
    """MOCK: canned responses keyed by path."""
    routes = {}

    def _reply(self):
        status, body, delay = self.routes.get(self.path, (404, b'{"ok": false, "error": {"code": "not_found"}}', 0))
        time.sleep(delay)
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.end_headers()
        self.wfile.write(body)

    do_GET = _reply

    def do_POST(self):
        n = int(self.headers.get('Content-Length', 0))
        self.server.last_body = json.loads(self.rfile.read(n) or b'{}')
        self._reply()

    def log_message(self, *a):
        pass


@pytest.fixture(scope='module')
def mock_gateway():
    srv = ThreadingHTTPServer(('127.0.0.1', 0), MockGatewayHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    MockGatewayHandler.routes = {
        '/ok': (200, b'{"ok": true, "result": {"x": 1}}', 0),
        '/refused': (409, b'{"ok": false, "error": {"code": "estop", "message": "machine in e-stop"}}', 0),
        '/html': (200, b'<html>nope</html>', 0),
        '/slow': (200, b'{"ok": true, "result": {}}', 1.0),
        '/post': (200, b'{"ok": true, "result": {"done": true}}', 0),
    }
    yield srv
    srv.shutdown()


def client(srv, timeout=0.3):
    return GatewayClient(f'http://127.0.0.1:{srv.server_address[1]}', timeout)


def test_ok_result(mock_gateway):
    assert client(mock_gateway).get('/ok') == {'x': 1}


def test_post_sends_json_body(mock_gateway):
    assert client(mock_gateway).post('/post', {'name': 'door_open_req', 'value': 1}) == {'done': True}
    assert mock_gateway.last_body == {'name': 'door_open_req', 'value': 1}


def test_controller_refusal_is_gateway_error_not_unreachable(mock_gateway):
    with pytest.raises(GatewayError) as ei:
        client(mock_gateway).post('/refused')
    assert not isinstance(ei.value, GatewayUnreachable)
    assert ei.value.code == 'estop' and ei.value.http_status == 409


def test_non_json_is_unreachable(mock_gateway):
    with pytest.raises(GatewayUnreachable):
        client(mock_gateway).get('/html')


def test_http_timeout_is_unreachable(mock_gateway):
    t0 = time.monotonic()
    with pytest.raises(GatewayUnreachable):
        client(mock_gateway, timeout=0.2).get('/slow')
    assert time.monotonic() - t0 < 0.9


def test_connection_refused_is_unreachable():
    with pytest.raises(GatewayUnreachable) as ei:
        GatewayClient('http://127.0.0.1:9', 0.5).get('/status')
    assert ei.value.code == 'unreachable'


def test_status_conversion_mm_to_m():
    snap = json.load(open(FIXTURE))
    m = convert.status_msg(snap, convert.ControllerStatus().header.stamp, 0.007)
    assert m.connected and m.gateway_reachable
    for i in range(3):
        assert m.position_machine_m[i] == pytest.approx(snap['position']['machine_mm'][i] / 1000)
        assert m.work_offset_m[i] == pytest.approx(snap['offsets']['g5x_mm'][i] / 1000)
    assert m.work_offset_name == 'G54'
    assert convert.joint_positions_m(snap) == pytest.approx([v / 1000 for v in snap['position']['joints_mm']])


def test_disconnected_snapshot_has_reason_and_no_fake_values():
    m = convert.status_msg({'connected': False, 'reason': 'milltask not running'},
                           convert.ControllerStatus().header.stamp, 0.01)
    assert not m.connected and m.gateway_reachable
    assert m.reason == 'milltask not running' and m.task_state == ''


def test_io_conversion_keeps_names_and_order():
    snap = json.load(open(FIXTURE))
    m = convert.io_msg(snap, convert.IoState().header.stamp)
    assert m.output_names == list(snap['io']['outputs'])
    assert m.input_values == [bool(v) for v in snap['io']['inputs'].values()]


def test_program_none_and_record():
    stamp = convert.ProgramState().header.stamp
    assert convert.program_msg(None, stamp).state == 'NONE'
    m = convert.program_msg({'run_id': 'a1', 'program': 'p.ngc', 'state': 'FAILED',
                             'fault_code': 'door_open_timeout', 'errors': ['CNC_FAULT door_open_timeout'],
                             'duration_s': 5.1, 'end_marker_seen': False}, stamp)
    assert (m.state, m.fault_code, m.errors) == ('FAILED', 'door_open_timeout', ['CNC_FAULT door_open_timeout'])


def test_connection_state_transitions_do_not_crash_logging():
    """Regression J-015: rclpy pins one severity per logging call site; flapping
    reachable/unreachable used to raise ValueError and kill the poll thread.
    Node is pointed at a closed port (no gateway, nothing mocked)."""
    import rclpy
    from rclpy.parameter import Parameter
    from cnc_bridge.bridge_node import CncBridge
    rclpy.init()
    try:
        node = CncBridge(parameter_overrides=[Parameter('gateway_url', value='http://127.0.0.1:9')])
        for reachable, connected in [(True, True), (True, False), (False, False), (True, True), (False, False)]:
            node._log_transition(reachable, connected, 'unit test')
        assert node._poll_thread.is_alive()
        node.destroy_node()
    finally:
        rclpy.shutdown()
