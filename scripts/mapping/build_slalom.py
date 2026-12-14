"""Generate paired RMUL slalom worlds and occupancy grids (metres, map = world)."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'src/simulation/srm27_gazebo_simulator/worlds/srm_empty.sdf'
POLES = [(8, 2), (2, 3), (8, 4), (2, 5)]
RADIUS = 0.03
SCALE = 50  # pixels per metre


def route():
    yield 2, 1.5
    for x, y in POLES:
        sign = 1 if x == 8 else -1
        for i in range(25):
            a = math.pi * i / 24
            yield x + sign * .65 * math.sin(a), y - .5 * math.cos(a)
    yield 8, 5.5


def build(tunnel):
    name = 'rmul_slalom' + ('_tunnel' if tunnel else '')
    folder = ROOT / 'maps' / name
    sim = folder / 'simulation'
    sim.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(BASE)
    world = tree.find('world')
    grid = Image.new('L', (10 * SCALE, 7 * SCALE), 254)
    draw = ImageDraw.Draw(grid)
    link = ET.SubElement(ET.SubElement(world, 'model', name=name), 'link', name='field')
    ET.SubElement(world[-1], 'static').text = 'true'

    def shape(key, x, y, z, size, color, yaw=0, solid=True):
        for kind in (['collision', 'visual'] if solid else ['visual']):
            node = ET.SubElement(link, kind, name=key + '_' + kind)
            ET.SubElement(node, 'pose').text = f'{x:.6f} {y:.6f} {z:.6f} 0 0 {yaw:.6f}'
            geom = ET.SubElement(node, 'geometry')
            if size is None:
                cyl = ET.SubElement(geom, 'cylinder')
                ET.SubElement(cyl, 'radius').text = str(RADIUS)
                ET.SubElement(cyl, 'length').text = '1.2'
            else:
                ET.SubElement(ET.SubElement(geom, 'box'), 'size').text = ' '.join(map(str, size))
            if kind == 'visual':
                material = ET.SubElement(node, 'material')
                for tag in ('ambient', 'diffuse'):
                    ET.SubElement(material, tag).text = color + ' 1'
        if solid and z - (size[2] / 2 if size else 0.6) < 0.246:
            w, h = size[:2] if size else (2 * RADIUS, 2 * RADIUS)
            # Conservatively mark all cells intersecting the footprint, flipping map Y.
            bounds = (math.floor((x-w/2)*SCALE), math.floor((7-y-h/2)*SCALE),
                      math.ceil((x+w/2)*SCALE)-1, math.ceil((7-y+h/2)*SCALE)-1)
            (draw.rectangle if size else draw.ellipse)(bounds, fill=0)

    for i, (x, y) in enumerate(POLES, 1):
        shape(f'pole{i}', x, y, .6, None, '0.02 0.02 0.02')
    # 房间边界：不再使用四面平直薄墙，而是由连续相接、深浅交替的墙段组成。
    # 每个墙段向场地内侧有不同程度的凸出，形成可碰撞的凹凸墙面；房间内不放置其它物体。
    wall_color = '0.25 0.32 0.4'
    depths = [0.04, 0.10, 0.025, 0.075, 0.05, 0.12, 0.03, 0.085]
    wall_h = 0.8
    seg = 0.5
    # 下/上墙：20 段；左/右墙：14 段。段间略微重叠，避免碰撞缝隙。
    for side, y0, inward in (('bottom', 0.05, 1), ('top', 6.95, -1)):
        for i in range(20):
            depth = depths[i % len(depths)]
            x = (i + 0.5) * seg
            shape(f'wall_{side}_{i}', x, y0 + inward * depth / 2, wall_h / 2,
                  (seg + 0.012, 0.10 + depth, wall_h), wall_color)
    for side, x0, inward in (('left', 0.05, 1), ('right', 9.95, -1)):
        for i in range(14):
            depth = depths[(i + 3) % len(depths)]
            y = (i + 0.5) * seg
            shape(f'wall_{side}_{i}', x0 + inward * depth / 2, y, wall_h / 2,
                  (0.10 + depth, seg + 0.012, wall_h), wall_color)
    for label,x,y,color in [('start',2,1.5,'0.05 0.65 0.24'), ('finish',8,5.5,'0.95 0.35 0.05')]:
        shape(label,x,y,.002,(.8,.8,.001),color,solid=False)
    config = dict(world=name, world_sdf='world.sdf', gui_config='', gui=True,
                  robot=dict(name='red_standard_robot1', x=2., y=1.5, z=.002, yaw=0.),
                  velocity=dict(cmd_vel_topic='cmd_vel_sim', gz_command_topic='cmd_vel',
                                odom_topic='odometry', command_timeout=2., publish_rate=200.),
                  navigation_map=f'../{name}.yaml', trajectory_source='topic',
                  map_to_odom=dict(x=2., y=1.5, yaw=0.), terrain_vehicle_height=.246)
    if tunnel:
        for side in (-1, 1):
            shape(f'side{side}',5,3.5+side*.43,.125,(1.5,.06,.25),'0.1 0.32 0.55')
        shape('roof',5,3.5,.275,(1.5,.92,.05),'0.95 0.55 0.08')
        config.update(passage_model=[[3.5,3.5,6.5,3.5,.35,.75,2.25,.75,2.25]],
                      passage_static_half_width=.4, passage_surfaces=[[0.,.25]])
    ET.indent(tree)
    tree.write(sim/'world.sdf', encoding='utf-8', xml_declaration=True)
    grid.save(folder/f'{name}.pgm')
    metadata = dict(image=f'{name}.pgm', resolution=1/SCALE, origin=[0.,0.,0.],
                    mode='trinary', negate=0, occupied_thresh=.65, free_thresh=.196)
    for path, data in [(folder/f'{name}.yaml', metadata), (sim/'sim.yaml', config)]:
        path.write_text(yaml.safe_dump(data, sort_keys=False))
    goals = dict(frame_id='map', spawn=dict(x=2.,y=1.5,yaw=0.), goal=dict(x=8.,y=5.5,yaw=0.),
                 waypoints=[dict(x=round(x,4),y=round(y,4)) for x,y in route()])
    (sim/'goals.json').write_text(json.dumps(goals, indent=2)+'\n')


if __name__ == '__main__':
    for with_tunnel in (False, True):
        build(with_tunnel)
