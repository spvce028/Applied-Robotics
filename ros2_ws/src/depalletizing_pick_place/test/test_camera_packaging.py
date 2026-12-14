"""Keep the new camera executables and dependencies discoverable."""

import ast
from collections import Counter
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


def test_camera_entry_points():
    """Keep commands unique and their reorganized modules discoverable."""
    tree = ast.parse((ROOT / 'setup.py').read_text())
    setup = next(node for node in ast.walk(tree)
                 if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                 and node.func.id == 'setup')
    entry_points = next(item.value for item in setup.keywords if item.arg == 'entry_points')
    scripts = ast.literal_eval(entry_points)['console_scripts']
    names = [entry.split('=', 1)[0].strip() for entry in scripts]
    assert len(names) == len(set(names)), 'Duplicate console_scripts names'
    assert {'simulated_camera', 'camera_visualization', 'scene_visualization'} <= set(names)
    for entry in scripts:
        target = entry.split('=', 1)[1].strip()
        module_name, function_name = target.split(':')
        relative = Path(*module_name.split('.'))
        module_path = ROOT / relative.with_suffix('.py')
        module = ast.parse(module_path.read_text())
        assert any(isinstance(node, ast.FunctionDef) and node.name == function_name
                   for node in module.body), target
        # find_packages() only installs directories that are Python packages.
        for parent in module_path.parents:
            if parent == ROOT:
                break
            assert (parent / '__init__.py').is_file(), parent


def test_camera_dependencies():
    """Declare message, TF, geometry and YAML runtime dependencies."""
    package = ET.parse(ROOT / 'package.xml').getroot()
    runtime = {tag.text for tag in package if tag.tag in ('depend', 'exec_depend')}
    assert {'rclpy', 'depalletizing_msgs', 'depalletizing_interfaces', 'tf2_ros',
            'geometry_msgs', 'visualization_msgs', 'python3-yaml'} <= runtime
    counts = Counter((tag.tag, tag.text) for tag in package)
    for dependency in ('geometry_msgs', 'visualization_msgs'):
        assert counts['depend', dependency] == 1
    assert counts['exec_depend', 'python3-yaml'] == 1


def test_camera_configs_are_installed():
    """Include both the source scene and RViz display in the installed package."""
    tree = ast.parse((ROOT / 'setup.py').read_text())
    constants = {node.value for node in ast.walk(tree)
                 if isinstance(node, ast.Constant) and isinstance(node.value, str)}
    assert {'config/*.yaml', 'config/*.rviz'} <= constants
    assert (ROOT / 'config/scene.yaml').is_file()
    assert (ROOT / 'config/camera.rviz').is_file()
