"""Shared helpers for ROS integration/simulation tests (no mocks)."""
import threading
import time

import requests

GW = 'http://127.0.0.1:5200'


def wait_future(fut, timeout):
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    assert ev.wait(timeout), f'future not done within {timeout} s'
    return fut.result()


def call(client, req, timeout=15.0):
    assert client.wait_for_service(timeout_sec=5.0), f'{client.srv_name} not available'
    return wait_future(client.call_async(req), timeout)


def wait_for(pred, timeout, what):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        try:
            if pred():
                return
        except (AttributeError, TypeError, IndexError, KeyError):
            pass
        time.sleep(0.02)
    raise AssertionError(f'timed out after {timeout} s waiting for {what}')


def gw_get(path):
    r = requests.get(GW + path, timeout=2).json()
    assert r['ok'], r
    return r['result']


def gw_post(path, body=None, timeout=35):
    r = requests.post(GW + path, json=body or {}, timeout=timeout).json()
    assert r['ok'], r
    return r['result']


def io_val(io, name):
    if name in io.output_names:
        return io.output_values[io.output_names.index(name)]
    return io.input_values[io.input_names.index(name)]
