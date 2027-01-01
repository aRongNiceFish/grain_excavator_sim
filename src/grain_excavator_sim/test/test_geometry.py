import sys
from pathlib import Path
from math import cos, sin, radians, dist, tan
from itertools import combinations
from urllib.parse import unquote, urlparse
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
import world


def config():
    return yaml.safe_load((PACKAGE / 'config/demo.yaml').read_text())


def test_fk():
    cfg = config()
    for (_, _, q), (_, _, r, z, pitch, _) in zip(world.plan(cfg), cfg['path']):
        _, b, a, k = q
        assert world.BOOM*cos(b)+world.STICK*cos(b+a) == pytest.approx(r)
        assert world.PIVOT-world.BOOM*sin(b)-world.STICK*sin(b+a) == pytest.approx(z)
        assert b+a+k == pytest.approx(radians(pitch))


def test_world():
    tree = world.build(config())
    assert len(tree.findall('.//joint')) == 4
    bucket = tree.find(".//link[@name='bucket']")
    assert len([c for c in bucket.findall('collision') if c.get('name').startswith('tooth')]) == 5
    assert len(tree.findall('.//visual/plugin')) == 8
    assert not tree.findall('.//collision/geometry/mesh')
    for uri in tree.findall('.//visual/geometry/mesh/uri'):
        assert Path(unquote(urlparse(uri.text).path)).is_file()


@pytest.mark.parametrize('mode, count', [('coarse', 72), ('fine', 243)])
def test_grain_modes(mode, count):
    cfg = dict(config(), grain_mode=mode)
    tree = world.build(cfg)
    assert int(tree.findtext(".//model/plugin/count")) == count
    grains = tree.findall(".//link[@name='kernel']")
    assert len(grains) == count
    assert sum(float(g.findtext('inertial/mass')) for g in grains) == pytest.approx(72)
    for a, b in combinations(world.pile(cfg), 2):
        assert dist(a[:3], b[:3]) >= a[3]+b[3]


def test_ship_hold_scene():
    cfg = yaml.safe_load((PACKAGE/'config/ship_hold.yaml').read_text())
    scene = world.build(cfg, controlled=True, hydraulic=True, autonomy=True)
    for side, axis, sign in [('port', 1, 1), ('starboard', 1, -1),
                             ('bow', 0, 1), ('stern', 0, -1)]:
        wall = scene.find(f".//model[@name='ship_{side}_wall']/link")
        for kind in ('visual', 'collision'):
            plate = wall.find(f"{kind}[@name='inner_plate_{kind}']")
            assert float(plate.findtext('geometry/box/size').split()[1-axis]) == 24.
            center = sign*(12. - cfg['ship_hold']['top_inset']/2)
            assert float(plate.findtext('pose').split()[axis]) == pytest.approx(center)
    floor = scene.find(".//model[@name='yard']/link/collision/geometry/box")
    assert list(map(float, floor.findtext('size').split()[:2])) == [26., 26.]
    assert scene.find(".//model[@name='zone_A']") is None
    grains = scene.findall(".//link[@name='kernel']")
    assert len(grains) == 390
    assert sum(m.get('name', '').startswith('cargo_terrace_')
               for m in scene.findall('.//model')) == 3
    first = scene.find(".//model[@name='grain_0']")
    assert first is not None
    assert first.findtext("link/visual/laser_retro") == '1000'
    assert float(first.findtext('pose').split()[0]) == pytest.approx(2.85)
    assert float(first.findtext('pose').split()[2]) == pytest.approx(.07)
    for sensor in scene.findall(".//link[@name='swing']/sensor[@type='gpu_ray']"):
        assert sensor.findtext('ray/range/max') == '7.0'
        assert sensor.findtext('ray/scan/horizontal/samples') == '49'
        assert sensor.findtext('ray/scan/vertical/samples') == '24'


def test_legacy_config():
    cfg = config()
    del cfg['grain_mode']
    assert len(list(world.pile(cfg))) == 72
    with pytest.raises(ValueError):
        list(world.pile(dict(cfg, grain_mode='invalid')))


def test_reject_unreachable():
    with pytest.raises(ValueError):
        world.angles(10, 2, 0, 0)


def test_manual_chassis():
    cfg = config()
    tree = world.build(cfg, manual=True)
    model = tree.find(".//model[@name='excavator']")
    assert tree.find(".//model[@name='tracks']") is None
    assert model.findtext("joint[@name='swing_joint']/parent") == 'chassis'
    assert model.findtext("plugin[@name='grain_cycle']/manual") == '1'
    for side in ('left_track', 'right_track'):
        assert model.findtext(f"plugin[@name='tracks']/{side}") == side
        assert model.find(f"link[@name='{side}']/collision") is not None
    for j, name in enumerate(('boom', 'arm', 'bucket'), 1):
        limits = model.find(f"joint[@name='{name}_joint']/axis/limit")
        path = world.plan(cfg)
        for _, _, q in path:
            assert float(limits.findtext('lower')) < q[j]-path[0][2][j] < float(limits.findtext('upper'))


@pytest.mark.parametrize('manual', [False, True])
def test_cab_camera(manual):
    tree = world.build(config(), manual=manual)
    swing = tree.find(".//model[@name='excavator']/link[@name='swing']")
    sensor = swing.find("sensor[@name='cab_camera']")
    assert sensor.get('type') == 'camera'
    x, y, z, _, pitch, yaw = map(float, sensor.findtext('pose').split())
    assert 1.10 < x < 1.22 and .55 < y < .82 and z > .86
    assert 0 < pitch < radians(45) and yaw < 0
    assert sensor.findtext('camera/image/format') == 'R8G8B8'
    assert sensor.findtext('plugin/frame_name') == 'cab_camera_optical_frame'
    plugin = sensor.find('plugin')
    prefix = plugin.findtext('ros/namespace') + '/' + plugin.findtext('camera_name')
    rviz = yaml.safe_load((PACKAGE / 'config/cab_camera.rviz').read_text())
    displays = rviz['Visualization Manager']['Displays']
    image = next(d for d in displays if d['Class'] == 'rviz_default_plugins/Image')
    assert image['Topic']['Value'] == prefix + '/image_raw'
    assert image['Topic']['Reliability Policy'] == 'Best Effort'
    assert swing.find("visual[@name='cab_camera_lens']") is not None
    assert len(swing.findall('collision')) == 1


def test_camera_disabled():
    tree = world.build(config(), camera_enabled=False)
    assert tree.find(".//sensor[@name='cab_camera']") is None
    assert tree.find(".//visual[@name='cab_camera_lens']") is None


@pytest.mark.parametrize('profile, horizontal, vertical', [
    ('standard', 122, 57), ('dense', 182, 85)])
def test_vehicle_lidars_and_collision_frames_match_sdf(profile, horizontal, vertical):
    import xml.etree.ElementTree as ET
    from description import description
    cfg = config()
    assert not world.build(cfg).findall('.//sensor/ray')
    scene = world.build(cfg, controlled=True, hydraulic=True, autonomy=True, lidar_profile=profile)
    robot = ET.fromstring(description(scene, False, 'dtt_hydraulic', PACKAGE/'config'))
    house = scene.find(".//link[@name='swing']")
    assert len(scene.findall('.//sensor/ray')) == 4
    for model in ('excavator', 'tracks'):
        for visual in scene.findall(f".//model[@name='{model}']/link/visual"):
            assert visual.findtext('laser_retro') == '65535'
    assert not scene.findall(".//model[@name='yard']//laser_retro")
    for grain in scene.findall(".//link[@name='kernel']/visual"):
        assert grain.findtext('laser_retro') == '1000'
    for side, yaw in [('front', 0), ('left', 90), ('rear', 180), ('right', -90)]:
        name = 'lidar_' + side
        sensor = house.find(f"sensor[@name='{name}']")
        pose = list(map(float, sensor.findtext('pose').split()))
        assert pose[-1] == pytest.approx(radians(yaw))
        assert sensor.findtext('plugin/ros/namespace') == '/grain/lidar'
        assert sensor.findtext('plugin/ros/remapping') == '~/out:='+side
        assert sensor.findtext('plugin/output_type') == 'sensor_msgs/PointCloud2'
        assert sensor.findtext('plugin/frame_name') == name+'_link'
        assert sensor.get('type') == 'gpu_ray'
        assert sensor.find("plugin[@filename='libgrain_gpu_ray_alignment.so']") is not None
        if side == 'rear':
            assert pose[:3] == [-1.95, 0., .88]
        assert sensor.findtext('ray/scan/vertical/samples') == str(vertical)
        assert sensor.findtext('ray/scan/horizontal/samples') == str(horizontal)
        assert sensor.findtext('ray/scan/vertical/resolution') == '1'
        angles = [float(sensor.findtext(f'ray/scan/{axis}/{limit}_angle'))
                  for axis in ('horizontal', 'vertical') for limit in ('min', 'max')]
        assert angles == pytest.approx(list(map(radians, (-60, 60, -55, 33))))
        joint = robot.find(f"joint[@name='{name}_link_joint']")
        assert joint.find('parent').get('link') == 'swing'
        origin = joint.find('origin')
        assert list(map(float, (origin.get('xyz')+' '+origin.get('rpy')).split())) == pose
    for link in ('base_link', 'swing', 'boom', 'arm', 'bucket'):
        sdf = scene.find(".//model[@name='tracks']/link" if link == 'base_link'
                         else f".//link[@name='{link}']")
        boxes = robot.findall(f"link[@name='{link}']/collision")
        assert len(boxes) == len(sdf.findall('collision')) > 0
        for box, part in zip(boxes, sdf.findall('collision')):
            assert box.find('geometry/box').get('size') == part.findtext('geometry/box/size')
            origin = box.find('origin')
            assert origin.get('xyz')+' '+origin.get('rpy') == part.findtext('pose')


def test_lidar_reference_scene():
    cfg = config()
    mode = dict(controlled=True, hydraulic=True, autonomy=True)
    assert not world.build(cfg, **mode).findall(".//model[@name='target_front']")
    with pytest.raises(ValueError):
        world.build(cfg, lidar_test=True)
    scene = world.build(cfg, lidar_test=True, **mode)
    for side, height in zip(('front', 'left', 'rear', 'right'), (2, 3, 4, 5)):
        target = scene.find(f".//model[@name='target_{side}']")
        assert target.findtext('static') == 'true'
        for kind in ('visual', 'collision'):
            box = target.find('link/'+kind)
            assert float(box.findtext('pose').split()[2]) == height/2
            assert float(box.findtext('geometry/box/size').split()[2]) == height


def test_lidar_rviz_layers():
    manager = yaml.safe_load((PACKAGE/'config/lidar.rviz').read_text())['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'world'
    clouds = [d for d in manager['Displays'] if d['Class'].endswith('/PointCloud2')]
    assert all(d['Enabled'] == d['Value'] for d in clouds)
    active = {d['Topic']['Value']: d for d in clouds if d['Enabled']}
    sides = {'/autonomy/non_ground_points/'+s for s in ('front', 'left', 'rear', 'right')}
    assert set(active) == sides | {'/autonomy/ground_points', '/autonomy/above_ground_voxels'}
    assert len({active[t]['Color'] for t in sides}) == 4
    assert all(d['Topic']['Reliability Policy'] == 'Best Effort' for d in active.values())
    assert active['/autonomy/above_ground_voxels']['Style'] == 'Boxes'


@pytest.mark.parametrize('manual,camera', [(False, True), (True, False)])
def test_control_description(manual, camera):
    from description import description, AXES
    import xml.etree.ElementTree as ET
    tree = world.build(config(), manual, camera, True)
    robot = ET.fromstring(description(tree, manual, 'standard', PACKAGE/'config'))
    hardware = robot.find('ros2_control')
    assert [j.get('name') for j in hardware.findall('joint')] == [a+'_joint' for a in AXES]
    assert len(hardware.findall('joint/command_interface')) == 4
    assert len(hardware.findall('joint/state_interface')) == 8
    initial = world.plan(config())[0][2]
    for name, q in zip(AXES, initial):
        joint = robot.find(f"joint[@name='{name}_joint']")
        assert float(joint.find('origin').get('rpy').split()[1]) == pytest.approx(q)
        if name in world.LIMITS:
            lo, hi = world.LIMITS[name]
            assert float(joint.find('limit').get('lower')) == pytest.approx(lo-q)
            assert float(joint.find('limit').get('upper')) == pytest.approx(hi-q)
    assert (robot.find("link[@name='cab_camera_optical_frame']") is not None) == camera
    assert robot.find("joint[@name='bucket_tip_link_joint']").get('type') == 'fixed'


@pytest.mark.parametrize('hydraulic', [True, False])
def test_action_timing(hydraulic):
    from trajectory import goal_for
    cfg = config()
    tree = world.build(cfg, controlled=True, hydraulic=hydraulic)
    plugin = tree.find(".//plugin[@name='grain_cycle']")
    points = goal_for(plugin).trajectory.points
    steps = world.plan(cfg)
    assert len(points) == cfg['cycles']*len(steps)
    assert list(points[0].positions) == list(points[-1].positions) == [0.]*4
    stamp = points[-1].time_from_start
    assert stamp.sec+stamp.nanosec*1e-9 == pytest.approx(56.64 if hydraulic else 52.2)
    for stage, (_, dt, angles) in zip(plugin.findall('stage'), steps):
        actual, *q = map(float, stage.text.split())
        assert actual >= dt-1e-8
        assert q == pytest.approx(angles)


def test_dtt_control_description_and_relief():
    from description import description
    import xml.etree.ElementTree as ET
    tree = world.build(config(), controlled=True, hydraulic=True)
    robot = ET.fromstring(description(tree, False, 'dtt_hydraulic', PACKAGE/'config', .4))
    params = {p.get('name'): p.text for p in robot.findall('.//ros2_control/hardware/param')}
    assert params['drive'] == 'dtt_hydraulic'
    assert params['dtt_relief'] == '0.4'
    assert len(robot.findall('.//ros2_control/joint/command_interface[@name="velocity"]')) == 4
    assert len(robot.findall('.//ros2_control/joint/state_interface')) == 8
    with pytest.raises(ValueError):
        description(tree, False, 'dtt_hydraulic', PACKAGE/'config', 0.)


def test_obstacle_has_visible_and_physical_box():
    cfg = config()
    cfg['obstacles'] = [dict(center=[3.8, 2., 1.6], size=[.65, .55, 3.2])]
    model = world.build(cfg).find(".//model[@name='obstacle_0']")
    assert model.findtext('static') == 'true'
    for kind in ('visual', 'collision'):
        part = model.find('link/'+kind)
        assert part.findtext('pose') == '3.8 2 1.6 0 0 0'
        assert part.findtext('geometry/box/size') == '0.65 0.55 3.2'
    cfg['obstacles'][0]['size'][0] = -1
    with pytest.raises(ValueError):
        world.build(cfg)


def test_continuum_ship():
    cfg = yaml.safe_load((PACKAGE/'config/ship_bulk.yaml').read_text())
    options = dict(controlled=True, hydraulic=True, autonomy=True)
    scene = world.build(cfg, **options)
    assert scene.find(".//link[@name='kernel']") is None
    assert not any(m.get('name', '').startswith('cargo_terrace_') for m in scene.findall('.//model'))
    assert scene.find(".//visual/plugin[@filename='libgrain_bulk_visual.so']") is not None
    model = scene.find(".//model[@name='excavator']")
    bulk = model.find("plugin[@filename='libgrain_bulk.so']")
    assert int(bulk.findtext('cells')) * float(bulk.findtext('spacing')) == pytest.approx(24.)
    assert len(bulk.findall('heap')) == 2
    assert float(bulk.findtext('mu_static')) == pytest.approx(tan(radians(25.)), abs=1e-10)
    assert float(bulk.findtext('mu_fast')) == pytest.approx(.78)
    assert float(bulk.findtext('bed_damping')) == 8.
    for angle in (20., 30.):
        alt = dict(cfg['continuum'], angle_of_repose_deg=angle)
        plugin = world.build(dict(cfg, continuum=alt), **options).find(".//plugin[@name='grain_bulk']")
        assert float(plugin.findtext('mu_static')) == pytest.approx(tan(radians(angle)))
    legacy = dict(cfg['continuum'], mu_static=.50)
    del legacy['angle_of_repose_deg'], legacy['bed_damping']
    plugin = world.build(dict(cfg, continuum=legacy), **options).find(".//plugin[@name='grain_bulk']")
    assert float(plugin.findtext('mu_static')) == .50
    assert float(plugin.findtext('bed_damping')) == 0.
    assert model.findtext("plugin[@name='grain_cycle']/count") == '0'
    assert len(model.findall(".//sensor[@type='gpu_ray']")) == 4
    with pytest.raises(ValueError):
        world.build(cfg)
    with pytest.raises(ValueError):
        world.build(dict(cfg, cargo_modules=[{}]), **options)
    for key, value in [('cells', 0), ('solid', 500.), ('heaps', []),
                       ('angle_of_repose_deg', 0.), ('angle_of_repose_deg', 90.),
                       ('angle_of_repose_deg', float('nan')), ('bed_damping', -1.),
                       ('mu_static', .2), ('mu_fast', .1),
                       ('density', float('nan')), ('heaps', [[12., 0., 1., .5]])]:
        with pytest.raises(ValueError):
            world.build(dict(cfg, continuum=dict(cfg['continuum'], **{key: value})), **options)
