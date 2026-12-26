#!/usr/bin/env python3
# Copyright 2026 SRM
# SPDX-License-Identifier: Apache-2.0

"""把现场量出的梁中心和通行方向写成洞哨过洞配置。仅处理离线地图。"""

import argparse
import math
from pathlib import Path

import yaml
from PIL import Image, ImageDraw

SCENE = Path(__file__).resolve().parents[2] / "maps/rmul_2027/simulation/sim.yaml"


def build_profile(map_file, holes, *, confirmed=False, preview=None):
    scene = yaml.safe_load(SCENE.read_text(encoding="utf-8"))
    # 复用 RMUL 的相对尺寸。重新扫图后，绝对位置和朝向全部来自现场标注。
    ax, ay, bx, by, width, wall_begin, wall_end, begin, end = scene["passage_model"][0]
    length = math.hypot(bx - ax, by - ay)
    center = (begin + end) / 2
    half_width = scene["passage_static_half_width"]
    meta = yaml.safe_load(map_file.read_text(encoding="utf-8"))
    ox, oy, yaw = meta["origin"]
    scale = meta["resolution"]
    if not all(map(math.isfinite, (ox, oy, yaw, scale))) or scale <= 0:
        raise ValueError("地图原点或分辨率无效")
    with Image.open(map_file.parent / meta["image"]) as image:
        grid = image.convert("L")
    canvas = grid.convert("RGB") if preview else None
    draw = ImageDraw.Draw(canvas) if canvas else None

    def pixel(x, y):
        dx, dy = x - ox, y - oy
        col = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / scale)
        row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / scale)
        if not (0 <= col < grid.width and 0 <= row < grid.height):
            raise ValueError(f"通道坐标 ({x:.3f}, {y:.3f}) 超出地图范围，请检查 map 坐标和角度")
        return col, grid.height - 1 - row

    lanes = []
    blocked = []
    for number, (x, y, angle) in enumerate(holes, 1):
        if not all(map(math.isfinite, (x, y, angle))):
            raise ValueError("洞位坐标与角度必须为有限数值")
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))

        def point(along, side=0.0):
            return (round(x + (along - center) * c - side * s, 6),
                    round(y + (along - center) * s + side * c, 6))

        start, finish = point(0.0), point(length)
        lanes.append([*start, *finish, width, wall_begin, wall_end, begin, end])
        # 只检查原始栅格，不清除梁投影、未知格或占用格。
        samples = math.ceil(2 * length / scale)
        for i in range(samples + 1):
            p = pixel(*point(i * length / samples))
            gray = grid.getpixel(p)
            value = gray / 255.0
            occupancy = value if meta.get("negate") else 1.0 - value
            # 旧调试台导出的地图也用 205 表示未知，但 free_thresh=0.25 会把它误读成空地。
            if gray == 205 or occupancy >= meta["free_thresh"]:
                blocked.append(number)
                break
        for side in (-half_width, half_width):
            wall = [pixel(*point(t, side)) for t in (wall_begin, wall_end)]
            if draw:
                draw.line(wall, fill="#0091ff")
        if draw:
            draw.line([pixel(*start), pixel(*finish)], fill="#00a040")
            for t in (begin, end):
                draw.line([pixel(*point(t, side)) for side in (-half_width, half_width)],
                          fill="#ff5814")
    if canvas:
        with preview.open("xb") as stream:
            canvas.save(stream, format="PNG")
    if blocked:
        raise ValueError(f"第 {blocked} 个洞的中线穿过未知格或占用格，请复核地图和标注")
    return {
        "map_name": map_file.stem, "robot_model": "dongshao", "calibrated": confirmed,
        "terrain_vehicle_height": scene["terrain_vehicle_height"],
        "passage_static_half_width": half_width,
        "passage_costmap_resolution": scene["passage_costmap_resolution"],
        "passage_model": lanes,
        "passage_surfaces": [[0.0, 0.250] for _ in lanes],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path, help="新地图的 YAML 文件路径")
    parser.add_argument("--hole", type=float, nargs=3, action="append", required=True,
                        metavar=("X", "Y", "YAW_DEG"),
                        help="梁中心的 map 坐标（米）和通行轴从 +X 逆时针的角度（度），每洞给一次")
    parser.add_argument("--preview", type=Path, help="生成叠加预览 PNG，绿线为通行轴，蓝线为侧壁，橙线为梁")
    parser.add_argument("--confirm", action="store_true",
                        help="已核实坐标、250 mm 净高、平地和 RMUL 侧壁尺寸，写入当前地图目录")
    args = parser.parse_args()
    try:
        map_file = args.map.resolve(strict=True)
        profile = build_profile(map_file, args.hole, confirmed=args.confirm, preview=args.preview)
        content = yaml.safe_dump(profile, sort_keys=False)
        if args.confirm:
            target = map_file.with_name("passage_profile.yaml")
            with target.open("x", encoding="utf-8") as stream:
                stream.write(content)
            print(f"已写入 {target}")
        else:
            print(content)
            print("仅预览，未启用过洞。现场核对后用 --confirm 写入。")
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
