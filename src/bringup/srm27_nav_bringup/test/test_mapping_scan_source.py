"""Check mapping uses registered geometry with a physical height band."""
import ast
from pathlib import Path


def test_mapping_scan_uses_registered_cloud():
    path = Path(__file__).resolve().parents[1] / 'launch/nav2_slam_launch.py'
    tree = ast.parse(path.read_text())
    assignment = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                      and any(isinstance(t, ast.Name) and t.id == 'start_pointcloud_to_laserscan_node'
                              for t in n.targets))
    kwargs = {kw.arg: kw.value for kw in assignment.value.keywords}
    assert ('cloud_in', 'registered_scan') in ast.literal_eval(kwargs['remappings'])
    overrides = ast.literal_eval(kwargs['parameters'].elts[1])
    assert overrides == dict(min_height=0.10, max_height=1.00,
                            min_intensity=0.0, max_intensity=255.0)
