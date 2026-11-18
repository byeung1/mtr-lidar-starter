"""Regression checks: production navigation must not regain pose-oracle inputs."""
import ast
from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]


def test_production_modules_have_no_ground_truth_subscriptions_or_imports():
    for path in (PACKAGE/'vrx_nav2').glob('*.py'):
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                assert 'pose_v_pb2' not in (node.module or ''), path
                assert 'ground_truth' not in (node.module or ''), path
            if isinstance(node, ast.Constant) and isinstance(node.value, str):
                assert '/pose/info' not in node.value, path
                assert '/model/wamv/pose' not in node.value, path
                assert node.value != '/nav/ground_truth', path


def test_only_sensor_localization_is_selectable_and_installed():
    for name in ('navigation.launch.py', 'interfaces.launch.py'):
        tree = ast.parse((PACKAGE/'launch'/name).read_text())
        declarations = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
                        and isinstance(n.func, ast.Name) and n.func.id == 'DeclareLaunchArgument'
                        and n.args and isinstance(n.args[0], ast.Constant) and n.args[0].value == 'localization']
        assert len(declarations) == 1
        choices = next(k.value for k in declarations[0].keywords if k.arg == 'choices')
        assert ast.literal_eval(choices) == ['gps_imu']
    constants = [n.value for n in ast.walk(ast.parse((PACKAGE/'setup.py').read_text()))
                 if isinstance(n, ast.Constant) and isinstance(n.value, str)]
    assert not any('ground_truth =' in value for value in constants)
