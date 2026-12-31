"""MINCO optimization stays in the planner for every controller configuration."""
import ast
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import tempfile
import unittest
from unittest.mock import patch
import yaml

ROOT = Path(__file__).resolve().parents[1]


class RewrittenYaml:
    def __init__(self, path):
        self.path = str(path)

    def perform(self, context):
        return self.path


def _load_rewriter():
    tree = ast.parse((ROOT / "launch/nav2_stack_launch.py").read_text())
    definitions = [node for node in tree.body if
                   isinstance(node, (ast.ClassDef, ast.FunctionDef)) and
                   node.name in ("MincoPlannerParams", "_apply_real_geometry")]
    namespace = {"RewrittenYaml": RewrittenYaml, "yaml": yaml, "copy": copy, "math": math}
    exec(compile(ast.Module(body=definitions, type_ignores=[]), "<launch>", "exec"), namespace)
    return namespace["MincoPlannerParams"]


def rewrite(tmp_path, source=None, plugin="srm27_nav_planner::YAstarGlobalPlanner", yastar=None,
            minco=None, opt_frequency=None, limits=None, passage_model=None):
    follow = {
        "plugin": "srm27_minco_controller::MincoMpcController",
        "minco": {"w_reference": 17.0, "min_piece_duration": 0.07},
        "safety": {"robot_radius": 0.433, "clearance_margin": 0.02,
                   "use_center_space_costmap": True},
    }
    if limits is not None:
        follow["limits"] = limits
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
    if passage_model is not None:
        config["planner_server"]["ros__parameters"]["passage_model"] = passage_model
    path = tmp_path / "params.yaml"
    path.write_text(yaml.safe_dump(config))
    _load_rewriter()(path).perform(SimpleNamespace(launch_configurations={}))
    return yaml.safe_load(path.read_text())


REAL_PARAMS = ("nav2_params_srm_minco.yaml", "nav2_params_srm_minco_fakeyaw.yaml")


def _rewrite_real(filename, model="dongshao", mode="normal", passage_profile="", measured=None,
                  use_measured_profile=True):
    source = ROOT / "config/real/current" / filename
    original = source.read_text()
    config = yaml.safe_load(original)
    if measured is not None:
        config["real_robot_geometry"]["ros__parameters"]["dongshao"]["normal"].update(measured)
    if not use_measured_profile:
        config.pop("real_robot_geometry", None)
    radius = {"legacy": 0.33, "cos": 0.388, "dongshao": 0.433 if mode == "normal" else 0.533}[model]
    geometry = {"collision": {"envelope_radius": radius, "overall_height": 1.0},
                "lidar": {"rpy": [0.0, 0.0, 0.0]}}
    if model == "dongshao":
        geometry["dongshao"] = {"mode": mode}
    description = SimpleNamespace(real_geometry=lambda *args, **kwargs: geometry,
                                  gravity_from_mounting=lambda rpy: [0.0, 0.0, -9.81])
    settings = {"zlio_input_type": "livox", "robot_model": model,
                "dongshao_mode": mode, "passage_profile": passage_profile}
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "params.yaml"
        path.write_text(yaml.safe_dump(config))
        with patch.dict(sys.modules, {"srm_robot_description": description}):
            _load_rewriter()(path).perform(SimpleNamespace(launch_configurations=settings))
        result = yaml.safe_load(path.read_text())
    assert source.read_text() == original
    return result


def test_real_dongshao_normal_uses_measured_radius_for_080m_target():
    for filename in REAL_PARAMS:
        config = _rewrite_real(filename)
        assert "real_robot_geometry" not in config
        follow = config["controller_server"]["ros__parameters"]["FollowPath"]
        planner = config["planner_server"]["ros__parameters"]
        assert follow["safety"]["robot_radius"] == 0.35
        assert follow["safety"]["clearance_margin"] == 0.0146
        assert follow["safety"]["unknown_is_obstacle"] is True
        assert planner["GridBased"]["safety"] == follow["safety"]
        assert math.isclose(planner["yastar"]["minimum_clearance"], 0.3646)
        assert math.isclose(follow["recovery"]["stuck_clearance"], 0.3646)
        assert math.isclose(follow["recovery"]["escaped_clearance"], 0.3746)
        for name in ("local_costmap", "global_costmap"):
            costmap = config[name][name]["ros__parameters"]
            assert costmap["robot_radius"] == 0.40
            assert costmap["footprint_padding"] == 0.0
            assert costmap["inflation_layer"]["inflation_radius"] >= 0.40


def test_real_measured_radius_preserves_other_models_and_passage_geometry():
    cases = (("legacy", "normal", "", 0.33), ("cos", "normal", "", 0.388),
             ("dongshao", "passage", "", 0.533))
    for filename in REAL_PARAMS:
        original = yaml.safe_load((ROOT / "config/real/current" / filename).read_text())
        for model, mode, passage_profile, radius in cases:
            config = _rewrite_real(filename, model, mode, passage_profile)
            follow = config["controller_server"]["ros__parameters"]["FollowPath"]
            old_safety = original["controller_server"]["ros__parameters"]["FollowPath"]["safety"]
            assert follow["safety"]["robot_radius"] == old_safety["robot_radius"]
            assert follow["safety"]["clearance_margin"] == old_safety["clearance_margin"]
            for name in ("local_costmap", "global_costmap"):
                costmap = config[name][name]["ros__parameters"]
                old_costmap = original[name][name]["ros__parameters"]
                assert costmap["robot_radius"] == old_costmap["robot_radius"]
                assert "footprint_padding" not in costmap


def test_real_without_measured_profile_keeps_yaml_radius_below_cad():
    for filename in REAL_PARAMS:
        original = yaml.safe_load((ROOT / "config/real/current" / filename).read_text())
        config = _rewrite_real(filename, use_measured_profile=False)
        follow = config["controller_server"]["ros__parameters"]["FollowPath"]
        old_follow = original["controller_server"]["ros__parameters"]["FollowPath"]
        assert follow["safety"] == old_follow["safety"]
        for name in ("local_costmap", "global_costmap"):
            assert (config[name][name]["ros__parameters"]["robot_radius"] ==
                    original[name][name]["ros__parameters"]["robot_radius"])


def test_real_passage_profile_does_not_restore_cad_radius():
    for filename in REAL_PARAMS:
        config = _rewrite_real(filename, passage_profile="calibrated_passage.yaml")
        follow = config["controller_server"]["ros__parameters"]["FollowPath"]
        assert follow["safety"]["robot_radius"] == 0.35
        for name in ("local_costmap", "global_costmap"):
            assert config[name][name]["ros__parameters"]["robot_radius"] == 0.40


def test_real_measured_geometry_rejects_invalid_values():
    for measured in ({"robot_radius": -0.35}, {"robot_radius": float("nan")},
                     {"clearance_margin": -0.01}, {"clearance_margin": float("inf")},
                     {"costmap_radius": 0.36}, {"costmap_radius": float("nan")}):
        with unittest.TestCase().assertRaises(ValueError):
            _rewrite_real(REAL_PARAMS[0], measured=measured)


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
            assert planner["GridBased"]["minco"]["adaptive_avoidance"] is True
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


def test_passage_keeps_shared_speed_limit_in_minco_runtime_rewrite():
    with tempfile.TemporaryDirectory() as directory:
        config = rewrite(Path(directory), passage_model=[2.55, 7.76, 5.05, 7.76,
                                                         0.35, 0.38856, 2.11144,
                                                         1.075, 1.425],
                         limits={"max_linear_speed": 3.0,
                                 "max_linear_accel": 10.0,
                                 "max_angular_speed": 10.0,
                                 "max_angular_accel": 30.0})
    follow = config["controller_server"]["ros__parameters"]["FollowPath"]
    planner = config["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["limits"] == {"max_linear_speed": 3.0,
                                  "max_linear_accel": 10.0,
                                  "max_angular_speed": 10.0,
                                  "max_angular_accel": 30.0}
    assert follow["limits"] == planner["limits"]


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
