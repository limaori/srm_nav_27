"""MINCO optimization stays in the planner for every controller configuration."""
import ast
import copy
from pathlib import Path
from types import SimpleNamespace

import tempfile
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[1]


class RewrittenYaml:
    def __init__(self, path):
        self.path = str(path)

    def perform(self, context):
        return self.path


def rewrite(tmp_path, source=None, plugin="srm27_nav_planner::YAstarGlobalPlanner", yastar=None,
            minco=None, opt_frequency=None):
    tree = ast.parse((ROOT / "launch/nav2_stack_launch.py").read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "MincoPlannerParams")
    namespace = {"RewrittenYaml": RewrittenYaml, "yaml": yaml, "copy": copy}
    exec(compile(ast.Module(body=[cls], type_ignores=[]), "<launch>", "exec"), namespace)
    follow = {
        "plugin": "srm27_minco_controller::MincoMpcController",
        "minco": {"w_reference": 17.0, "min_piece_duration": 0.07},
        "safety": {"robot_radius": 0.433, "clearance_margin": 0.02,
                   "use_center_space_costmap": True},
    }
    if source is not None:
        follow["trajectory_source"] = source
    config = {
        "controller_server": {"ros__parameters": {"FollowPath": follow}},
        "planner_server": {"ros__parameters": {
            "planner_plugins": ["GridBased"], "GridBased": {"plugin": plugin},
            "yastar": yastar or {}, "MincoPlanner": {"minco": minco or {}}}},
    }
    if opt_frequency is not None:
        config["planner_server"]["ros__parameters"]["MincoPlanner"]["opt_frequency"] = opt_frequency
    path = tmp_path / "params.yaml"
    path.write_text(yaml.safe_dump(config))
    namespace["MincoPlannerParams"](path).perform(SimpleNamespace(launch_configurations={}))
    return yaml.safe_load(path.read_text())


def test_only_planner_owns_optimizer():
    for source in (None, "topic"):
        for plugin in ("srm27_nav_planner::YAstarGlobalPlanner",
                       "nav2_theta_star_planner/ThetaStarPlanner"):
            with tempfile.TemporaryDirectory() as directory:
                config = rewrite(Path(directory), source, plugin)
            follow = config["controller_server"]["ros__parameters"]["FollowPath"]
            planner = config["planner_server"]["ros__parameters"]
            assert follow["trajectory_source"] == "topic"
            assert "minco" not in follow
            assert follow["validator"]["min_piece_duration"] == 0.07
            assert planner["GridBased"]["plugin"] == "srm27_minco_planner::MincoPlanner"
            assert planner["GridBased"]["minco"]["w_reference"] == 17.0
            assert planner["GridBased"]["safety"] == follow["safety"]
            assert planner["yastar"]["plugin"] == "srm27_nav_planner::YAstarGlobalPlanner"
            assert planner["GridBased"]["trajectory_topic"] == "planning/minco_trajectory"


def test_removed_internal_source_fails_clearly():
    with tempfile.TemporaryDirectory() as directory:
        with unittest.TestCase().assertRaisesRegex(RuntimeError, "removed"):
            rewrite(Path(directory), "internal")


def test_scene_yastar_overrides_survive_minco_frontend_migration():
    with tempfile.TemporaryDirectory() as directory:
        config = rewrite(Path(directory), yastar={"goal_recovery_radius": 0.15})
    planner = config["planner_server"]["ros__parameters"]
    assert planner["yastar"]["goal_recovery_radius"] == 0.15
    assert planner["GridBased"]["yastar_plugin_name"] == "yastar"


def test_explicit_planner_tuning_overrides_legacy_defaults():
    with tempfile.TemporaryDirectory() as directory:
        config = rewrite(Path(directory), minco={"w_reference": 100.0, "w_jerk": 0.1})
    planner = config["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["minco"]["w_reference"] == 100.0
    assert planner["minco"]["w_jerk"] == 0.1
    assert planner["minco"]["min_piece_duration"] == 0.07
    assert "minco" not in config["controller_server"]["ros__parameters"]["FollowPath"]


def test_planner_frequency_uses_scene_override_or_legacy_default():
    for requested, expected in ((15.0, 15.0), (None, 10.0)):
        with tempfile.TemporaryDirectory() as directory:
            config = rewrite(Path(directory), opt_frequency=requested)
        assert config["planner_server"]["ros__parameters"]["GridBased"]["opt_frequency"] == expected


def test_controller_has_no_planning_worker():
    package = ROOT.parents[1] / "controller/srm27_minco_controller"
    header = (package / "include/srm27_minco_controller/minco_mpc_controller.hpp").read_text()
    source = (package / "src/minco_mpc_controller.cpp").read_text()
    for removed in ("PlanningWorker", "MincoOptimizerConfig", "requestReplan",
                    "harvestPlanningResult", "updateWarmStart", "ReplanManager"):
        assert removed not in header + source
    assert 'declare("trajectory_source", std::string("topic"))' in source
    assert "validator_.validate" in source


def test_tunnel_uses_planning_topic():
    scene = yaml.safe_load((ROOT.parents[2] / "maps/rmul_slalom_tunnel/simulation/sim.yaml").read_text())
    assert scene["trajectory_source"] == "topic"


if __name__ == "__main__":
    suite = unittest.TestSuite(unittest.FunctionTestCase(test) for name, test in
                               list(globals().items()) if name.startswith("test_"))
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
