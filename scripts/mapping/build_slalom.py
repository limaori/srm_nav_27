"""Generate paired RMUL slalom worlds and occupancy grids (metres, map = world)."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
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
    # Align the scanned room with the course by rigid motion only.
    ref = ROOT / 'maps/ul_wzxt/ul_wzxt.yaml'
    meta = yaml.safe_load(ref.read_text())
    scan = cv2.imread(str(ref.with_name(meta['image'])), cv2.IMREAD_GRAYSCALE)
    _, free = cv2.threshold(scan, 255 * (1 - meta['free_thresh']), 255, cv2.THRESH_BINARY)
    contours, _ = cv2.findContours(free, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    room = max(contours, key=cv2.contourArea)
    center, _, angle = cv2.minAreaRect(room)
    # Offset the wall centerline outward by one scan cell (half wall thickness).
    outline = cv2.dilate(free, cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3)))
    contours, _ = cv2.findContours(outline, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    edge = cv2.approxPolyDP(max(contours, key=cv2.contourArea), 0.85, True)
    transform = cv2.getRotationMatrix2D(center, angle - 90, meta['resolution'])
    transform[:, 2] -= center
    # Rotate the previous alignment 180 degrees about the course center (5, 3.5).
    boundary = [(4.8 + x, 3.05 - y) for x, y in
                cv2.transform(edge.astype('float64'), transform)[:, 0]]

    origin_y = -1.0
    grid = Image.new('L', (10 * SCALE, 8 * SCALE), 0)
    draw = ImageDraw.Draw(grid)
    top = origin_y + grid.height / SCALE
    draw.polygon([(x * SCALE, (top - y) * SCALE) for x, y in boundary], fill=254)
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
            if key.startswith('wall_'):
                c, s = math.cos(yaw), math.sin(yaw)
                corners = [(x + u*c - v*s, y + u*s + v*c)
                           for u, v in [(-w/2, -h/2), (w/2, -h/2), (w/2, h/2), (-w/2, h/2)]]
                draw.polygon([(a*SCALE, (top-b)*SCALE) for a, b in corners], fill=0)
                return
            # Conservatively mark all cells intersecting the footprint, flipping map Y.
            bounds = (math.floor((x-w/2)*SCALE), math.floor((top-y-h/2)*SCALE),
                      math.ceil((x+w/2)*SCALE)-1, math.ceil((top-y+h/2)*SCALE)-1)
            (draw.rectangle if size else draw.ellipse)(bounds, fill=0)

    for i, (x, y) in enumerate(POLES, 1):
        shape(f'pole{i}', x, y, .6, None, '0.02 0.02 0.02')
    for i, ((x, y), (xx, yy)) in enumerate(zip(boundary, boundary[1:] + boundary[:1])):
        length = math.hypot(xx - x, yy - y)
        shade = 0.32 + 0.035 * (i % 3)
        shape(f'wall_{i}', (x + xx)/2, (y + yy)/2, 0.4,
              (round(length + 0.02, 6), 0.1, 0.8),
              f'{shade:.3f} {shade+.05:.3f} {shade+.1:.3f}', math.atan2(yy-y, xx-x))
    for label,x,y,color in [('start',2,1.5,'0.05 0.65 0.24'), ('finish',8,5.5,'0.95 0.35 0.05')]:
        shape(label,x,y,.002,(.8,.8,.001),color,solid=False)
    config = dict(world=name, world_sdf='world.sdf', gui_config='', gui=True,
                  robot=dict(name='red_standard_robot1', x=2., y=1.5, z=.002, yaw=0.),
                  velocity=dict(cmd_vel_topic='cmd_vel_sim', gz_command_topic='cmd_vel',
                                odom_topic='odometry', command_timeout=2., publish_rate=200.),
                  navigation_map=f'../{name}.yaml', trajectory_source='topic',
                  map_to_odom=dict(x=2., y=1.5, yaw=0.), terrain_vehicle_height=.246)
    if tunnel:
        half_width = 0.800 / 2  # 两侧墙内表面之间的净宽
        wall = 0.06
        for side in (-1, 1):
            shape(f'side{side}',5,3.5+side*(half_width+wall/2),.125,(.35,wall,.25),'0.1 0.32 0.55')
        shape('roof',5,3.5,.275,(.35,2*(half_width+wall),.05),'0.95 0.55 0.08')
        config.update(passage_costmap_resolution=.02, passage_model=[[4.5,3.5,5.5,3.5,half_width,.325,.675,.325,.675]],
                      passage_static_half_width=half_width, passage_surfaces=[[0.,.25]])
    ET.indent(tree)
    tree.write(sim/'world.sdf', encoding='utf-8', xml_declaration=True)
    grid.save(folder/f'{name}.pgm')
    metadata = dict(image=f'{name}.pgm', resolution=1/SCALE, origin=[0.,origin_y,0.],
                    mode='trinary', negate=0, occupied_thresh=.65, free_thresh=.196)
    for path, data in [(folder/f'{name}.yaml', metadata), (sim/'sim.yaml', config)]:
        path.write_text(yaml.safe_dump(data, sort_keys=False))
    goals = dict(frame_id='map', spawn=dict(x=2.,y=1.5,yaw=0.), goal=dict(x=8.,y=5.5,yaw=0.),
                 waypoints=[dict(x=round(x,4),y=round(y,4)) for x,y in route()])
    (sim/'goals.json').write_text(json.dumps(goals, indent=2)+'\n')


if __name__ == '__main__':
    for with_tunnel in (False, True):
        build(with_tunnel)
