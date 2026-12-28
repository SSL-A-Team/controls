"""ateam_controls_analysis stays free of ROS: no rclpy, ament, rosidl or message imports."""

import ast
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1] / 'ateam_controls_analysis'
FORBIDDEN = ('rclpy', 'rosidl', 'ament', 'launch', 'rosbag2', 'builtin_interfaces', 'std_msgs')


def _imports(path: Path):
    for node in ast.walk(ast.parse(path.read_text(), str(path))):
        if isinstance(node, ast.Import):
            yield from (a.name for a in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            yield node.module


def test_no_ros_imports():
    bad = []
    for path in sorted(PACKAGE.rglob('*.py')):
        for name in _imports(path):
            root = name.split('.')[0]
            if root in FORBIDDEN or root.endswith('_msgs') or root.endswith('_srvs'):
                bad.append(f'{path.name}: {name}')
    assert not bad, bad
