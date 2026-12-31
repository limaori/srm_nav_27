"""Shared wiring for point-cloud assisted MINCO navigation."""


def configure_minco_avoidance(config):
    """Configure the active planner and the two live collision maps together."""
    follow = config["controller_server"]["ros__parameters"]["FollowPath"]
    if (follow.get("plugin") != "srm27_minco_controller::MincoMpcController"
            or follow.get("trajectory_source", "topic") != "topic"):
        raise ValueError("MINCO 点云避障要求 MincoMpcController 和 trajectory_source=topic")

    # nav2_stack wraps YAstar/Theta* after the scene and speed overrides. A
    # pre-wrapped GridBased, however, already owns its own MINCO parameters.
    planner = config["planner_server"]["ros__parameters"]
    grid = planner["GridBased"]
    local = (grid if grid.get("plugin") == "srm27_minco_planner::MincoPlanner"
             else planner.setdefault("MincoPlanner", {}))
    local["velocity_field_topic"] = "dynamic_velocity_field"
    local.setdefault("minco", {})["adaptive_avoidance"] = True

    # Ext already contains its near field. Never mix observations acquired
    # at different times or retain a passing vehicle as a stationary wall.
    for name, source in (("local_costmap", "terrain_map"), ("global_costmap", "terrain_map_ext")):
        costmap = config[name][name]["ros__parameters"]
        inflation = costmap["inflation_layer"]
        inflation["inflation_radius"] = max(inflation["inflation_radius"], costmap["robot_radius"] + .02)
        layer = costmap["intensity_voxel_layer"]
        layer.update(hold_time=0.0, observation_sources=source)
        layer[source]["observation_persistence"] = 0.0
        costmap.update(update_frequency=20.0, publish_frequency=10.0)
    for name in ("terrain_analysis", "terrain_analysis_ext"):
        terrain = config[name]["ros__parameters"]
        terrain.update(decayTime=0.0, noDecayDis=0.0, voxelTimeUpdateThre=0.0)
