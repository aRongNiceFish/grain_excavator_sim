"""Build a Gazebo Classic world using the packaged ZX200 HD meshes."""
import argparse
from math import acos, atan2, cos, hypot, isclose, isfinite, radians, sin, tan
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

PIVOT, BOOM, STICK = 1.38, 3.65, 2.85
MESHES = Path(__file__).resolve().parents[1] / 'meshes'
PALETTE = {
    'orange': '1 .33 .035', 'frame': '.16 .18 .20', 'track': '.24 .22 .20',
    'steel': '.62 .67 .71', 'wear': '.49 .46 .41', 'bucket': '.27 .30 .33',
    'black': '.065 .08 .09', 'yellow': '1 .73 .05', 'white': '.95 .96 .93',
    'glass': '.09 .24 .31', 'cab': '.53 .57 .6', 'rust': '.40 .13 .10',
    'rust_light': '.56 .20 .15', 'green': '.1 .83 .42',
    'blue': '.1 .4 1', 'red': '1 .09 .045', 'pink': '1 .34 .62',
}
BUCKET_PROFILE = [(-.30, -.01), (.16, -.035), (.32, -.18), (.37, -.35),
             (.32, -.455), (.16, -.525), (-.13, -.56), (-.455, -.545), (-.71, -.525)]
TEAL, BLUE = '0.04 0.64 0.57', '0.11 0.42 0.87'



def angles(r, z, pitch, yaw):
    # Positive rotation around +Y points down. Choose the elbow-up solution.
    h = PIVOT - z
    c = (r*r + h*h - BOOM**2 - STICK**2) / (2*BOOM*STICK)
    if not (-1 < c < 1 and r > 0):
        raise ValueError(f'铲斗销轴超出工作半径 r={r}, z={z}')
    arm = acos(c)
    boom = atan2(h, r) - atan2(STICK*sin(arm), BOOM + STICK*cos(arm))
    return (yaw, boom, arm, radians(pitch) - arm - boom)


def plan(cfg):
    scale = cfg['time_scale']
    yaw = radians(cfg['dump_yaw_deg'])
    if not (0.5 <= scale <= 5 and 60 <= abs(cfg['dump_yaw_deg']) <= 180):
        raise ValueError('time_scale 需在 0.5～5，回转角绝对值需在 60～180 度')
    if not (isinstance(cfg['cycles'], int) and 1 <= cfg['cycles'] <= 100):
        raise ValueError('cycles 需为 1～100 的整数')
    if cfg['layers'] not in (1, 2, 3) or not (0 < cfg['friction'] <= 2):
        raise ValueError('layers 需为 1、2 或 3，friction 需在 (0, 2] 内')
    steps = []
    for name, seconds, r, z, pitch, side in cfg['path']:
        if not (side in ('A', 'B') and 0 < seconds <= 60 and
                all(map(isfinite, (r, z, pitch))) and name.isidentifier()):
            raise ValueError(f'非法路点 {name}')
        steps.append((name, seconds*scale, angles(r, z, pitch, yaw if side == 'B' else 0)))
    if len(steps) < 2 or steps[0][2] != steps[-1][2] or steps[0][2][0] != 0:
        raise ValueError('轨迹须从 A 区开始，最后回到起始姿态')
    return steps


def tag(parent, kind, value=None, **attrs):
    child = ET.SubElement(parent, kind, **attrs)
    if isinstance(value, (list, tuple)):
        value = ' '.join(f'{v:.12g}' for v in value)
    if value is not None:
        child.text = str(value)
    return child


def pose(x=0, y=0, z=0, pitch=0, yaw=0):
    return (x, y, z, 0, pitch, yaw)


def material(visual, color):
    mat = tag(visual, 'material')
    tag(mat, 'ambient', color+' 1')
    tag(mat, 'diffuse', color+' 1')


def mesh(link, name, color=None, scale=(1, 1, 1), where=pose()):
    visual = tag(link, 'visual', name=name)
    tag(visual, 'pose', where)
    geo = tag(tag(visual, 'geometry'), 'mesh')
    tag(geo, 'uri', (MESHES / (name+'.stl')).as_uri())
    tag(geo, 'scale', scale)
    material(visual, color or PALETTE[name.split('_')[-1]])
    return visual


def paint(link, group, colors):
    for color in colors.split():
        mesh(link, group+'_'+color)


def shape(link, name, xyz, size, color=None, friction=0.65):
    # Leave collision primitives invisible when a detailed mesh covers them.
    for kind in (['visual', 'collision'] if color else ['collision']):
        part = tag(link, kind, name=name+'_'+kind)
        tag(part, 'pose', xyz)
        geo = tag(part, 'geometry')
        if isinstance(size, tuple):
            tag(tag(geo, 'box'), 'size', size)
        else:
            tag(tag(geo, 'sphere'), 'radius', size)
        if kind == 'visual':
            material(part, color)
            continue
        surf = tag(part, 'surface')
        ode = tag(tag(surf, 'friction'), 'ode')
        tag(ode, 'mu', friction)
        tag(ode, 'mu2', friction)
        contact = tag(tag(surf, 'contact'), 'ode')
        tag(contact, 'max_vel', 100)
        tag(contact, 'min_depth', 0.0002)


def plate(link, name, start, end, width, thickness, y=0):
    x, z = start
    dx, dz = end[0]-x, end[1]-z
    shape(link, name, pose(x+dx/2, y, z+dz/2, -atan2(dz, dx)),
          (hypot(dx, dz)+.012, width, thickness))


def fixed(world, name, location=pose()):
    model = tag(world, 'model', name=name)
    tag(model, 'static', 'true')
    tag(model, 'pose', location)
    return tag(model, 'link', name='base')


def inertia(link, mass, center, moments):
    body = tag(link, 'inertial')
    tag(body, 'pose', center)
    tag(body, 'mass', mass)
    tensor = tag(body, 'inertia')
    for key, val in zip(('ixx', 'iyy', 'izz'), moments):
        tag(tensor, key, val)


# Absolute pin angles (rad) for the simulated manual workspace.
LIMITS = {'boom': (-1.19, .12), 'arm': (.48, 2.44), 'bucket': (-2.70, .25)}


def mobile_base(model):
    base = tag(model, 'link', name='chassis')
    inertia(base, 3200, pose(z=.42), (1700, 3000, 3900))
    paint(base, 'tracks', 'frame track')
    shape(base, 'frame', pose(z=.50), (2.35, 1.20, .45))
    for name, y in [('left_track', .83), ('right_track', -.83)]:
        link = tag(model, 'link', name=name)
        tag(link, 'pose', pose(0, y, .33))
        inertia(link, 950, pose(), (60, 790, 790))
        shape(link, 'belt', pose(), (3.05, .47, .66))
        joint = tag(model, 'joint', name=name+'_mount', type='fixed')
        tag(joint, 'parent', 'chassis')
        tag(joint, 'child', name)
    drive = tag(model, 'plugin', name='tracks', filename='libSimpleTrackedVehiclePlugin.so')
    tag(drive, 'body', 'chassis')
    for side in ('left_track', 'right_track'):
        tag(drive, side, side)
    tag(drive, 'tracks_separation', 1.66)
    tag(drive, 'steering_efficiency', .7)
    tag(drive, 'track_mu', 1.1)
    tag(drive, 'track_mu2', .45)


def cab_camera(body):
    # Roof front edge, between the work lamps. Visuals only, no added inertia.
    x, y, z = 1.12, .69, .943
    pitch, yaw = radians(22), radians(-12)

    def part(name, where, color):
        visual = tag(body, 'visual', name='cab_camera_'+name)
        tag(visual, 'pose', where)
        material(visual, PALETTE[color])
        return tag(visual, 'geometry')

    mount = part('mount', pose(x, y, .887), 'frame')
    tag(tag(mount, 'box'), 'size', (.043, .048, .076))
    case = part('housing', pose(x, y, z, pitch, yaw), 'black')
    tag(tag(case, 'box'), 'size', (.07, .058, .05))

    def along(distance, tilt=pitch):
        return pose(x+distance*cos(pitch)*cos(yaw), y+distance*cos(pitch)*sin(yaw),
                    z-distance*sin(pitch), tilt, yaw)

    for name, distance, radius, length, color in [
            ('rim', .041, .020, .014, 'steel'), ('lens', .049, .016, .004, 'glass')]:
        geo = part(name, along(distance, pitch+radians(90)), color)
        cylinder = tag(geo, 'cylinder')
        tag(cylinder, 'radius', radius)
        tag(cylinder, 'length', length)

    sensor = tag(body, 'sensor', name='cab_camera', type='camera')
    tag(sensor, 'pose', along(.052))
    tag(sensor, 'update_rate', 15)
    tag(sensor, 'visualize', 'false')
    camera = tag(sensor, 'camera')
    tag(camera, 'horizontal_fov', radians(94))
    image = tag(camera, 'image')
    tag(image, 'width', 800)
    tag(image, 'height', 480)
    tag(image, 'format', 'R8G8B8')
    clip = tag(camera, 'clip')
    tag(clip, 'near', .03)
    tag(clip, 'far', 150)
    plugin = tag(sensor, 'plugin', name='cab_camera_driver', filename='libgazebo_ros_camera.so')
    tag(tag(plugin, 'ros'), 'namespace', '/grain')
    tag(plugin, 'camera_name', 'cab_camera')
    tag(plugin, 'frame_name', 'cab_camera_optical_frame')


LIDAR_PROFILES = {'standard': (122, 57), 'dense': (182, 85)}


def vehicle_lidars(body, profile, density=1., max_range=12.):
    horizontal, vertical = LIDAR_PROFILES[profile]
    if not (0.25 <= density <= 1. and 2. <= max_range <= 12.):
        raise ValueError('lidar_density 或 lidar_range 超出允许范围')
    horizontal = max(32, round(horizontal*density))
    vertical = max(24, round(vertical*density))
    # Mounts in the rotating house frame. The rear sensor clears the counterweight.
    for side, x, y, z, yaw in [('front', 1.14, .82, 1.04, 0),
                               ('left', .38, 1.02, 1.04, 90),
                               ('rear', -1.95, 0., .88, 180),
                               ('right', .55, -1.02, 1.04, -90)]:
        name = 'lidar_' + side
        foot = .84 if side in ('front', 'left') else -.16
        for suffix, height, size, color in [
                ('body', z, (.105, .105, .09), '.04 .16 .21'),
                ('mount', (z+foot)/2, (.045, .045, z-foot), PALETTE['steel'])]:
            visual = tag(body, 'visual', name=name+'_'+suffix)
            tag(visual, 'pose', pose(x, y, height))
            tag(tag(tag(visual, 'geometry'), 'box'), 'size', size)
            material(visual, color)
        sensor = tag(body, 'sensor', name=name, type='gpu_ray')
        tag(sensor, 'pose', pose(x, y, z, yaw=radians(yaw)))
        tag(sensor, 'always_on', 'true')
        tag(sensor, 'visualize', 'false')
        tag(sensor, 'update_rate', 3)
        ray = tag(sensor, 'ray')
        scan = tag(ray, 'scan')
        # Classic 11 caps vertical FOV at 90 degrees. Adjacent views overlap by 30.
        for direction, samples, lo, hi in [('horizontal', horizontal, -60, 60),
                                           ('vertical', vertical, -55, 33)]:
            axis = tag(scan, direction)
            tag(axis, 'samples', samples)
            tag(axis, 'resolution', 1)
            tag(axis, 'min_angle', radians(lo))
            tag(axis, 'max_angle', radians(hi))
        ranges = tag(ray, 'range')
        tag(ranges, 'min', .10)
        tag(ranges, 'max', max_range)
        tag(sensor, 'plugin', name=name+'_alignment', filename='libgrain_gpu_ray_alignment.so')
        driver = tag(sensor, 'plugin', name=name+'_points', filename='libgazebo_ros_ray_sensor.so')
        ros = tag(driver, 'ros')
        tag(ros, 'namespace', '/grain/lidar')
        tag(ros, 'remapping', '~/out:='+side)
        tag(driver, 'output_type', 'sensor_msgs/PointCloud2')
        tag(driver, 'frame_name', name+'_link')


def excavator(world, q, manual, camera, controlled):
    if not manual:
        base = fixed(world, 'tracks')
        paint(base, 'tracks', 'frame track')
        for side in (-1, 1):
            shape(base, f'track{side}', pose(0, .83*side, .34), (3.1, .48, .66))
    model = tag(world, 'model', name='excavator')
    if manual:
        mobile_base(model)

    def segment(name, parent, where, mass, com, moments):
        link = tag(model, 'link', name=name)
        tag(link, 'pose', where)
        inertia(link, mass, com, moments)
        joint = tag(model, 'joint', name=name+'_joint', type='revolute')
        tag(joint, 'parent', parent)
        tag(joint, 'child', name)
        axis = tag(joint, 'axis')
        tag(axis, 'xyz', (0, 0, 1) if name == 'swing' else (0, 1, 0))
        if (manual or controlled) and name in LIMITS:
            # SDF joint zero is the assembled pose, not the IK zero.
            initial = q[('swing', 'boom', 'arm', 'bucket').index(name)]
            lo, hi = LIMITS[name]
            if not lo <= initial <= hi:
                raise ValueError(f'{name} 初始角超出手动模式限位')
            limit = tag(axis, 'limit')
            tag(limit, 'lower', lo-initial)
            tag(limit, 'upper', hi-initial)
        return link

    body = segment('swing', 'chassis' if manual else 'world', pose(z=PIVOT),
                   2400, pose(-.45) if manual else pose(), (1100, 1400, 1900))
    paint(body, 'swing', 'orange black frame cab glass steel white yellow green blue red')
    if camera:
        cab_camera(body)
    shape(body, 'deck', pose(-.25, 0, -.34), (2.65, 2.1, .40))
    x, z, p = 0, PIVOT, 0
    for i, (name, parent, length, mass) in enumerate(
            [('boom', 'swing', BOOM, 560), ('arm', 'boom', STICK, 360)], 1):
        p += q[i]
        com = pose(length/2)
        moment = mass*length**2/12
        link = segment(name, parent, pose(x, 0, z, p), mass, com, (18, moment, moment))
        if name == 'boom':
            paint(link, name, 'orange black steel yellow white')
            spine = [(0, 0), (.60, .49), (1.67, .86), (2.10, .84), (length, 0)]
            for j, (a, b) in enumerate(zip(spine, spine[1:])):
                plate(link, f'section{j}', a, b, .32, .33)
        else:
            paint(link, name, 'orange steel')
            shape(link, 'beam', com, (length, .32, .35))
        x, z = x+length*cos(p), z-length*sin(p)
    bucket = segment('bucket', 'arm', pose(x, 0, z, p+q[3]), 190,
                     pose(-.35, 0, -.32), (48, 26, 52))
    paint(bucket, 'bucket', 'bucket steel wear')
    # Mid-surface of the curved shell after transforming ZX200 HD to our pin frame.
    shell = BUCKET_PROFILE
    for j, (a, b) in enumerate(zip(shell, shell[1:])):
        plate(bucket, f'shell{j}', a, b, 1.42, .04)
    for side in (-1, 1):
        plate(bucket, f'cheek{side}', (-.42, -.29), (.255, -.29), .045, .49, side*.71)
        plate(bucket, f'cutter{side}', (-.67, -.52), (-.30, -.02), .055, .12, side*.71)
    for j in range(5):
        plate(bucket, f'tooth{j}', (-.69, -.525), (-.89, -.536), .105, .05, (j-2)*.273)
    add_hydraulics(body)
    return model


def pile(cfg):
    layout = cfg.get('cargo_layout')
    if layout:
        columns, rows, layers = layout['columns'], layout['rows'], layout['layers']
        x0, y0, z0 = layout['origin']
        dx, dy, dz, radius = (layout[k] for k in ('spacing_x', 'spacing_y', 'spacing_z', 'radius'))
        if (min(columns, rows, layers) < 1 or min(dx, dy, dz, radius) <= 0 or
                not all(map(isfinite, [*layout['origin'], dx, dy, dz, radius]))):
            raise ValueError('cargo_layout 需要正的网格尺寸、间距和半径')
        shrink_columns = int(layout.get('shrink_columns_per_layer', 0))
        shrink_rows = int(layout.get('shrink_rows_per_layer', 0))
        for k in range(layers):
            layer_columns = columns-2*shrink_columns*k
            layer_rows = rows-2*shrink_rows*k
            if layer_columns <= 0 or layer_rows <= 0:
                break
            layer_x = x0+shrink_columns*k*dx
            layer_y = y0+shrink_rows*k*dy
            for i in range(columns):
                for j in range(rows):
                    if i >= layer_columns or j >= layer_rows:
                        continue
                    stagger = .5*(k % 2)
                    yield layer_x+i*dx+stagger*dx, layer_y+j*dy+stagger*dy, z0+k*dz, radius
        return
    if cfg.get('grain_mode', 'coarse') == 'coarse':
        for i in range(36*cfg['layers']):
            k, j = divmod(i, 36)
            yield 3.51+(j//6)*.216+k*.007, (j%6-2.5)*.216+k*.004, .108+k*.215, .105
        return
    if cfg['grain_mode'] != 'fine':
        raise ValueError('grain_mode 需为 fine 或 coarse')
    # Stagger the layers. Nine by nine by three gives the same total mass as
    # six by six by two at two thirds the radius.
    for k in range(round(1.5*cfg['layers'])):
        for i in range(9):
            for j in range(9):
                yield 4.05+(i-4)*.143+.07*(k%2), (j-4)*.143-.035+.07*(k%2), .072+k*.105, .07


def add_hydraulics(body):
    for part in ('boom_barrel', 'boom_rod', 'arm_barrel', 'arm_rod',
                 'bucket_barrel', 'bucket_rod', 'guide', 'side'):
        color = 'steel' if part.endswith('rod') else 'orange'
        visual = mesh(body, part+'_'+color)
        plugin = tag(visual, 'plugin', name=part, filename='libgrain_hydraulics.so')
        tag(plugin, 'part', part)


def build(cfg, manual=False, camera_enabled=True, controlled=False, hydraulic=False, autonomy=False,
          lidar_test=False, lidar_profile='standard'):
    if lidar_test and not autonomy:
        raise ValueError('雷达测试需要自主模式的传感器和控制器')
    bulk = cfg.get('continuum')
    if bulk is not None:
        if not autonomy or not cfg.get('ship_hold'):
            raise ValueError('连续粮食场景需要使用船舱和 auto 模式')
        if cfg.get('cargo_modules') or cfg.get('cargo_layout'):
            raise ValueError('连续粮食与刚体货堆不能同时启用')
    steps = plan(cfg)
    if autonomy:
        if manual or not controlled or not hydraulic:
            raise ValueError('自主模式需要固定底盘和液压控制器')
        steps = steps[:1]  # Only the assembled pose comes from the demo path.
    elif hydraulic and not manual:
        from flow_plan import retime
        steps = retime(steps)
    yaw = radians(cfg['dump_yaw_deg'])
    root = ET.Element('sdf', version='1.6')
    world = tag(root, 'world', name='grain_yard')
    physics = tag(world, 'physics', type='ode', name='ode')
    tag(physics, 'max_step_size', .002)
    tag(physics, 'real_time_update_rate', 500)
    engine = tag(physics, 'ode')
    solver = tag(engine, 'solver')
    tag(solver, 'iters', 65)
    tag(solver, 'sor', 1.1)
    constraints = tag(engine, 'constraints')
    tag(constraints, 'contact_max_correcting_vel', 100)
    tag(constraints, 'contact_surface_layer', .0002)
    scene = tag(world, 'scene')
    tag(scene, 'ambient', '.62 .65 .7 1')
    tag(scene, 'background', '.74 .82 .9 1')
    camera = tag(tag(world, 'gui'), 'camera', name='overview')
    if lidar_test:
        overview = pose(12, 13, 16, .70, -2.31)
    elif cfg.get('ship_hold'):
        overview = pose(1., -10., 9., .62, 1.47)
    else:
        overview = pose(9, 10, 6.8, .405, -2.31)
    tag(camera, 'pose', overview)
    light = tag(world, 'light', type='directional', name='sun')
    tag(light, 'pose', pose(z=12))
    tag(light, 'cast_shadows', 'true')
    tag(light, 'direction', '-.45 -.65 -1')
    tag(light, 'diffuse', '.77 .74 .70 1')
    ground = fixed(world, 'yard')
    extent = 200 if manual else 26
    if cfg.get('ship_hold'):
        hold = cfg['ship_hold']
        length = float(hold.get('length', 24.))
        width = float(hold.get('width', length))
        floor_size = (length+2., width+2., .2)
        floor_color = '.27 .24 .21'
    else:
        floor_size, floor_color = (extent, extent, .2), '.44 .49 .54'
    shape(ground, 'floor', pose(z=-.1), floor_size, floor_color, .9)
    if cfg.get('ship_hold'):
        ship_hold(world, cfg)
    else:
        # A shallow curb keeps the large proxy spheres from rolling out of the yard.
        for side, direction, color in [('A', 0, TEAL), ('B', yaw, BLUE)]:
            box = fixed(world, 'zone_'+side, pose(yaw=direction))
            for sign in (-1, 1):
                shape(box, f'rail{sign}', pose(4.2, sign*1.06, .14),
                      (3.20, .08, .28), color)
                shape(box, f'stop{sign}', pose(4.2+sign*1.56, 0, .14),
                      (.08, 2.04, .28), color)
    for i, obstacle in enumerate(cfg.get('obstacles', [])):
        center, size = obstacle['center'], obstacle['size']
        if (len(center) != 3 or len(size) != 3 or
                not all(map(isfinite, [*center, *size])) or min(size) <= 0):
            raise ValueError('障碍物需要三维中心坐标和正的长宽高')
        shape(fixed(world, f'obstacle_{i}'), 'box', pose(*center), tuple(size), PALETTE['red'])
    robot = excavator(world, steps[0][2], manual, camera_enabled, controlled)
    plugin = tag(robot, 'plugin', name='grain_cycle', filename='libgrain_cycle.so')
    tag(plugin, 'controlled', int(controlled))
    if autonomy:
        house = robot.find("link[@name='swing']")
        shape(house, 'cab', pose(.48, .69, .35), (1.30, .66, 1.00))
        if cfg.get('ship_hold'):
            # Local-range scan density keeps ODE / OctoMap responsive in the
            # large reflective enclosure while retaining overlapping 3D views.
            vehicle_lidars(house, lidar_profile,
                           float(cfg['ship_hold'].get('lidar_density', .55)),
                           float(cfg['ship_hold'].get('lidar_range', 9.)))
        else:
            vehicle_lidars(house, lidar_profile)
        # Reserved by lidar_fusion for self returns. The mesh still
        # occludes other surfaces and stays in the raw point cloud.
        tracks = world.find("model[@name='tracks']")
        for visual in robot.findall('link/visual') + tracks.findall('link/visual'):
            tag(visual, 'laser_retro', 65535)
        if lidar_test:
            # Reference faces stand outside the two bins. Offset the front
            # target so the parked arm does not occlude its entire center.
            for side, x, y, h, color in [
                    ('front', 6.8, 1.2, 2., 'orange'), ('left', -.8, 6.8, 3., 'green'),
                    ('rear', -6.8, 0., 4., 'blue'), ('right', .5, -6.8, 5., 'pink')]:
                size = (.6, 2.4, h) if abs(x) > abs(y) else (2.4, .6, h)
                shape(fixed(world, 'target_'+side), 'panel', pose(x, y, h/2), size, PALETTE[color])
        tag(plugin, 'autonomy', 1)
        tag(plugin, 'time_scale', cfg['time_scale'])
    tag(plugin, 'manual', int(manual))
    tag(plugin, 'cycles', cfg['cycles'])
    tag(plugin, 'yaw', yaw)
    if bulk is not None:
        hold = cfg['ship_hold']
        cells = bulk['cells']
        if (not isinstance(cells, int) or not 16 <= cells <= 512 or
                hold['length'] != hold['width']):
            raise ValueError('连续粮食场景需要正方形船舱和 16～512 的网格边长')
        spacing = hold['length']/cells
        volume = tag(robot, 'plugin', name='grain_bulk', filename='libgrain_bulk.so')
        tag(volume, 'cells', cells)
        tag(volume, 'spacing', spacing)
        # Preserve the pre-angle configuration and its undamped bed.
        legacy = 'mu_static' in bulk and 'angle_of_repose_deg' not in bulk
        angle = float(bulk.get('angle_of_repose_deg', 25.))
        if not 0. < angle < 90.:
            raise ValueError('安息角应在 0 到 90 度之间，不含端点')
        mu = float(bulk['mu_static']) if legacy else tan(radians(angle))
        if 'mu_static' in bulk and not isclose(float(bulk['mu_static']), mu, abs_tol=1e-6):
            raise ValueError('mu_static 与 angle_of_repose_deg 不一致')
        damping = float(bulk.get('bed_damping', 0. if legacy else 8.))
        if not isfinite(damping) or damping < 0.:
            raise ValueError('bed_damping 应为有限非负数')
        tag(volume, 'bed_damping', damping)
        for key in ('density', 'solid', 'diameter', 'mu_static', 'mu_fast', 'i0'):
            value = mu if key == 'mu_static' else bulk[key]
            if not isfinite(value) or value <= 0:
                raise ValueError('无效物料参数 '+key)
            tag(volume, key, value)
        if (bulk['solid'] < bulk['density'] or bulk['mu_fast'] < mu
                or not bulk['heaps']):
            raise ValueError('检查密度、粮堆和高速摩擦系数，mu_fast 应不小于 tan(安息角)')
        for heap in bulk['heaps']:
            x, y, radius, height = heap
            if (not all(map(isfinite, heap)) or min(height, radius) <= 0
                    or max(abs(x), abs(y))+radius > hold['length']/2
                    or height > hold['wall_height']):
                raise ValueError('粮堆尺寸或位置无效')
            tag(volume, 'heap', heap)
        anchor = tag(fixed(world, 'bulk_surface', pose(z=-1)), 'visual', name='surface')
        tag(tag(tag(anchor, 'geometry'), 'box'), 'size', (1, 1, 1))
        tag(anchor, 'plugin', name='bulk_draw', filename='libgrain_bulk_visual.so')
        tag(plugin, 'continuum', 1)
    grains = list(pile(cfg)) if bulk is None else []
    tag(plugin, 'count', len(grains))
    if autonomy:
        # All particles of the selected grain mode have the same radius.
        tag(plugin, 'grain_radius', grains[0][-1] if grains else bulk['diameter']/2)
        tag(plugin, 'inner_half_width', .71-.045/2)
        tag(plugin, 'profile', [v for pt in BUCKET_PROFILE for v in pt])
    for name, duration, q in steps:
        tag(plugin, 'stage', (duration, *q), name=name)

    for i, (x, y, z, radius) in enumerate(grains):
        model = tag(world, 'model', name=f'grain_{i}')
        tag(model, 'pose', pose(x, y, z))
        link = tag(model, 'link', name='kernel')
        mass = (radius/.105)**3
        inertia(link, mass, pose(), (.4*mass*radius**2,)*3)
        damping = tag(link, 'velocity_decay')
        tag(damping, 'linear', .002)
        tag(damping, 'angular', .009)
        color = ['.98 .70 .26', '.94 .60 .16', '1 .79 .38', '.95 .65 .19'][i % 4]
        visual = mesh(link, 'grain', color, (radius,)*3, pose(pitch=i*.67, yaw=i*2.4))
        # Reserved return intensity consumed by lidar_fusion to label material
        # voxels separately from fixed site obstacles.
        tag(visual, 'laser_retro', 1000)
        shape(link, 'seed', pose(), radius, friction=cfg['friction'])
    return ET.ElementTree(root)


def ship_hold(world, cfg):
    """Add a simple, collision-backed bulk carrier hold around the excavator."""
    hold = cfg.get('ship_hold', {})
    length = float(hold.get('length', 24.))
    width = float(hold.get('width', length))
    wall_height = float(hold.get('wall_height', 5.5))
    thickness = float(hold.get('wall_thickness', .32))
    inset = float(hold.get('top_inset', 1.15))
    if (not all(map(isfinite, (length, width, wall_height, thickness, inset))) or
            min(length, width, wall_height, thickness) <= 0 or
            inset < 0 or inset >= min(length, width)/3):
        raise ValueError('ship_hold 尺寸无效')

    half_l, half_w = length/2, width/2
    # The walls lean toward the hold at the top, matching the sloped hopper
    # sides visible in the reference photo. One collision-backed panel per side.
    angle = atan2(inset, wall_height)
    center_y = half_w-inset/2
    center_x = half_l-inset/2
    port = fixed(world, 'ship_port_wall')
    starboard = fixed(world, 'ship_starboard_wall')
    shape(port, 'inner_plate', (0, center_y, wall_height/2, angle, 0, 0),
          (length, thickness, wall_height), PALETTE['rust'], .8)
    shape(starboard, 'inner_plate', (0, -center_y, wall_height/2, -angle, 0, 0),
          (length, thickness, wall_height), PALETTE['rust'], .8)
    bow = fixed(world, 'ship_bow_wall')
    stern = fixed(world, 'ship_stern_wall')
    shape(bow, 'inner_plate', (center_x, 0, wall_height/2, 0, -angle, 0),
          (thickness, width, wall_height), PALETTE['rust'], .8)
    shape(stern, 'inner_plate', (-center_x, 0, wall_height/2, 0, angle, 0),
          (thickness, width, wall_height), PALETTE['rust'], .8)

    # Vertical stiffeners and two continuous girders give the hull a readable
    # steel structure at Gazebo scale while remaining simple ODE boxes.
    for i in range(1, int(length//2.4)):
        x = -half_l+i*2.4
        for side in (-1, 1):
            wall = port if side > 0 else starboard
            shape(wall, f'frame_{i}', (x, side*(center_y-.13), wall_height/2,
                  side*angle, 0, 0), (.16, .20, wall_height-.15), PALETTE['rust_light'], .85)
    for side in (-1, 1):
        wall = port if side > 0 else starboard
        shape(wall, 'upper_girder', (0, side*(half_w-inset+.08), wall_height-.24,
              side*angle, 0, 0), (length, .26, .34), PALETTE['rust_light'], .85)

    for xsign, wall in ((-1, stern), (1, bow)):
        shape(wall, 'upper_girder', (xsign*(half_l-inset+.08), 0, wall_height-.24,
              0, -xsign*angle, 0), (.34, width, .34), PALETTE['rust_light'], .85)

    # Static terraced cargo keeps most of the hold inexpensive to simulate.
    # A smaller dynamic grain patch near the excavator remains available for
    # bucket contact and material-transfer tests.
    cargo = cfg.get('cargo_modules', [])
    for i, module in enumerate(cargo):
        center, size = module['center'], module['size']
        if (len(center) != 3 or len(size) != 3 or
                not all(map(isfinite, [*center, *size])) or min(size) <= 0):
            raise ValueError('cargo_modules 需要有限的三维中心和正尺寸')
        shape(fixed(world, f'cargo_terrace_{i}'), 'bulk', pose(*center),
              tuple(size), module.get('color', '.89 .86 .76'), .78)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('config', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--manual', action='store_true')
    parser.add_argument('--no-camera', action='store_true')
    parser.add_argument('--drive', default='legacy')
    parser.add_argument('--dtt-relief', type=float, default=1.)
    parser.add_argument('--config-dir', type=Path)
    parser.add_argument('--urdf', type=Path)
    parser.add_argument('--tall-pile', action='store_true')
    parser.add_argument('--autonomy', action='store_true')
    parser.add_argument('--lidar-test', action='store_true')
    parser.add_argument('--lidar-profile', choices=LIDAR_PROFILES, default='standard')
    args = parser.parse_args()
    scene = yaml.safe_load(args.config.read_text())
    if args.tall_pile:
        bulk = scene.get('continuum', {})
        if not bulk.get('heaps') or 'tall_work_heap' not in bulk:
            parser.error('--tall-pile requires continuum.heaps and continuum.tall_work_heap')
        bulk['heaps'][0] = bulk['tall_work_heap']
    world_tree = build(scene, args.manual, not args.no_camera,
                       args.drive != "legacy", args.drive in ("hydraulic", "dtt_hydraulic"),
                       args.autonomy, args.lidar_test, args.lidar_profile)
    if args.drive != 'legacy':
        from description import description
        model = world_tree.find(".//model[@name='excavator']")
        control = tag(model, 'plugin', name='gazebo_ros2_control', filename='libgazebo_ros2_control.so')
        tag(control, 'parameters', args.config_dir/'controllers.yaml')
        if args.drive in ('hydraulic', 'dtt_hydraulic'):
            gains = 'dtt_gains.yaml' if args.drive == 'dtt_hydraulic' else 'hydraulic_gains.yaml'
            tag(control, 'parameters', args.config_dir/gains)
        args.urdf.write_text(description(world_tree, args.manual, args.drive, args.config_dir,
                                          args.dtt_relief))
    world_tree.write(args.output, encoding='utf-8', xml_declaration=True)
