"""HTTP client for the LinuxCNC gateway (no ROS dependencies).

Every call has an explicit timeout. Failures are raised as typed exceptions so
callers can tell "gateway unreachable" apart from "controller refused".
"""
import requests


class GatewayError(Exception):
    """Gateway answered with ok=false (controller refused, timeout, invalid request...)."""

    def __init__(self, code, message, http_status=None, details=None):
        super().__init__(f'{code}: {message}')
        self.code = code
        self.message = message
        self.http_status = http_status
        self.details = details or {}


class GatewayUnreachable(GatewayError):
    """No usable HTTP answer: connection refused, HTTP timeout, malformed response."""

    def __init__(self, message):
        super().__init__('unreachable', message)


class GatewayClient:
    def __init__(self, base_url, timeout_s=1.0):
        self.base_url = base_url.rstrip('/')
        self.timeout_s = float(timeout_s)
        # One Session per thread would be ideal; requests.Session is not
        # guaranteed thread-safe, so the client uses a fresh connection per call.

    def _request(self, method, path, body=None, timeout_s=None):
        url = self.base_url + path
        t = self.timeout_s if timeout_s is None else float(timeout_s)
        try:
            r = requests.request(method, url, json=body, timeout=t)
        except requests.Timeout:
            raise GatewayUnreachable(f'{method} {path}: no response within {t:.1f} s')
        except requests.RequestException as e:
            raise GatewayUnreachable(f'{method} {path}: {type(e).__name__}: {e}')
        try:
            data = r.json()
        except ValueError:
            raise GatewayUnreachable(f'{method} {path}: non-JSON response (HTTP {r.status_code})')
        if not isinstance(data, dict) or 'ok' not in data:
            raise GatewayUnreachable(f'{method} {path}: unexpected response shape')
        if not data['ok']:
            err = data.get('error') or {}
            raise GatewayError(err.get('code', 'error'), err.get('message', ''),
                               r.status_code, err.get('details'))
        return data.get('result')

    def get(self, path, timeout_s=None):
        return self._request('GET', path, None, timeout_s)

    def post(self, path, body=None, timeout_s=None):
        return self._request('POST', path, body or {}, timeout_s)
