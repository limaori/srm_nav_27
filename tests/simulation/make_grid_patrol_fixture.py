#!/usr/bin/env python3
"""Expose a map-specific test patrol through the existing behavior-tree search path."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", choices=("rmuc_2027", "rmul_2027"))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    route_file = Path(__file__).with_name("grid_stress_routes.json")
    routes = json.loads(route_file.read_text())[args.map]
    repo = route_file.resolve().parents[2]
    original = repo / "src/decision/backend/srm27_behavior/params/sentry_behavior.yaml"
    share = args.output / "share"
    resource = share / "ament_index/resource_index/packages/srm27_stress_patrol"
    resource.parent.mkdir(parents=True, exist_ok=True)
    resource.touch()
    trees = share / "srm27_stress_patrol/trees"
    trees.mkdir(parents=True, exist_ok=True)

    root = ET.Element("root", BTCPP_format="4")
    tree = ET.SubElement(root, "BehaviorTree", ID="stress_patrol")
    parallel = ET.SubElement(tree, "Parallel", success_count="2", failure_count="1")
    repeat = ET.SubElement(parallel, "Repeat", num_cycles="-1")
    cycle = ET.SubElement(repeat, "Sequence")
    for x, y in routes["autonomous"]:
        ET.SubElement(cycle, "SendNav2Goal", goal=f"{x};{y};0", action_name="navigate_to_pose")
        ET.SubElement(cycle, "Sleep", msec="250")
    ET.SubElement(parallel, "SubTree", ID="test_spin_speed", _autoremap="true")
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(trees / "stress_patrol.xml", encoding="unicode")

    config = yaml.safe_load(original.read_text())
    config["srm27_behavior_server"]["ros__parameters"]["behavior_trees"].append(
        "srm27_stress_patrol/trees"
    )
    (args.output / "params.yaml").write_text(yaml.safe_dump(config, sort_keys=False))


if __name__ == "__main__":
    main()
