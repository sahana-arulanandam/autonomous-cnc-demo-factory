"""UNIT tier: static checks for project rules that have already bitten us (no ROS graph needed)."""
import pathlib
import re

SRC = pathlib.Path(__file__).resolve().parents[2] / 'ros2_ws' / 'src'
# rclpy pins one severity per logging call site; choosing the method with a conditional expression
# raises "Logger severity cannot be changed between calls" the first time the branch flips (J-015, J-018).
CONDITIONAL_LOG = re.compile(r'\(\s*(?:self\.get_logger\(\)|\w*log\w*)\.\w+\s+if\s+.+\s+else\s+')


def test_no_conditional_logger_severity():
    offenders = []
    for f in SRC.rglob('*.py'):
        for n, line in enumerate(f.read_text().splitlines(), 1):
            if CONDITIONAL_LOG.search(line):
                offenders.append(f'{f.relative_to(SRC)}:{n}: {line.strip()}')
    assert not offenders, 'conditional logger severity (J-015):\n' + '\n'.join(offenders)


def test_rule_detector_catches_the_pattern():
    assert CONDITIONAL_LOG.search("(self.get_logger().info if ok else self.get_logger().error)(msg)")
    assert CONDITIONAL_LOG.search("(log.info if reachable else log.error)('x')")
    assert not CONDITIONAL_LOG.search("self.get_logger().info('if this else that')")


# Rule 2 (architecture): the gateway in the LinuxCNC container is the only integration boundary. Nothing on the ROS side
# may talk to LinuxCNC directly (python module linuxcnc, HAL module hal, or the halcmd tool).
ROOT = pathlib.Path(__file__).resolve().parents[2]
DIRECT_LINUXCNC = re.compile(r'^\s*(?:import\s+(?:linuxcnc|hal)\b|from\s+(?:linuxcnc|hal)\b)|halcmd')


def test_no_direct_linuxcnc_access_outside_gateway():
    offenders = []
    for base in (SRC, ROOT / 'job_manager', ROOT / 'scripts'):
        for f in base.rglob('*'):
            if f.suffix not in ('.py', '.sh') or '.venv' in f.parts or not f.is_file():
                continue
            for n, line in enumerate(f.read_text(errors='replace').splitlines(), 1):
                if DIRECT_LINUXCNC.search(line) and not line.lstrip().startswith('#'):
                    offenders.append(f'{f.relative_to(ROOT)}:{n}: {line.strip()}')
    assert not offenders, 'direct LinuxCNC access outside the gateway (rule 2):\n' + '\n'.join(offenders)


def test_boundary_detector_catches_the_pattern():
    assert DIRECT_LINUXCNC.search('import linuxcnc')
    assert DIRECT_LINUXCNC.search('from hal import component')
    assert DIRECT_LINUXCNC.search("subprocess.run(['halcmd', 'show'])")
    assert not DIRECT_LINUXCNC.search('import linuxcnc_gateway_client')
