"""Build URDF from the assembled SDF so both descriptions share pin zeroes."""
from math import pi
import xml.etree.ElementTree as ET
import xacro

AXES = ('swing', 'boom', 'arm', 'bucket')


def description(tree, manual, drive, folder, dtt_relief=1.):
    if not 0. < dtt_relief <= 1.:
        raise ValueError('dtt_relief must be in (0, 1]')
    robot = tree.find(".//model[@name='excavator']")
    plugin = robot.find("plugin[@name='grain_cycle']")
    q = list(map(float, plugin.findtext('stage').split()[1:]))
    doc = xacro.process_file(str(folder/'control.xacro'), mappings={
        'dtt_relief': str(dtt_relief),
        'manual': str(int(manual)), 'drive': drive, 'initial': ' '.join(map(str, q))})
    root = ET.fromstring(doc.toxml())
    sub = ET.SubElement

    def origin(element, values):
        sub(element, 'origin', xyz=' '.join(map(str, values[:3])),
            rpy=' '.join(map(str, values[3:])))

    def joint(parent, child, where, kind='fixed'):
        j = sub(root, 'joint', name=child+'_joint', type=kind)
        sub(j, 'parent', link=parent)
        sub(j, 'child', link=child)
        origin(j, where)
        return j

    def visuals(name, link):
        dest = sub(root, 'link', name=name)
        for item in link.findall('collision'):
            collision = sub(dest, 'collision', name=item.get('name'))
            origin(collision, item.findtext('pose').split())
            shape = item.find('geometry')[0]
            sub(sub(collision, 'geometry'), shape.tag, **{a.tag: a.text for a in shape})
        for v in link.findall('visual'):
            if v.find('plugin') is not None:
                continue  # moving cylinder meshes belong to the Gazebo visual plugin
            shape = v.find('geometry')[0]
            visual = sub(dest, 'visual')
            origin(visual, v.findtext('pose').split())
            geo = sub(visual, 'geometry')
            if shape.tag == 'mesh':
                sub(geo, 'mesh', filename=shape.findtext('uri'), scale=shape.findtext('scale'))
            else:
                sub(geo, shape.tag, **{p.tag: p.text for p in shape})
            mat = sub(visual, 'material', name=name+'_'+v.get('name'))
            sub(mat, 'color', rgba=v.findtext('material/diffuse'))

    base = robot.find("link[@name='chassis']") if manual else tree.find(".//model[@name='tracks']/link")
    visuals('base_link', base)
    for scanner in robot.findall("link[@name='swing']/sensor[@type='gpu_ray']"):
        frame = scanner.findtext('plugin/frame_name')
        sub(root, 'link', name=frame)
        joint('swing', frame, scanner.findtext('pose').split())
    parent = 'base_link'
    prev = None
    for index, name in enumerate(AXES):
        link = robot.find(f"link[@name='{name}']")
        visuals(name, link)
        xyz = list(map(float, link.findtext('pose').split()[:3]))
        if prev is not None:
            xyz = [sum((a-b)**2 for a, b in zip(xyz, prev))**.5, 0, 0]
        prev = list(map(float, link.findtext('pose').split()[:3]))
        axis = robot.find(f"joint[@name='{name}_joint']/axis")
        j = joint(parent, name, [*xyz, 0, q[index], 0], 'revolute' if index else 'continuous')
        sub(j, 'axis', xyz=axis.findtext('xyz'))
        limits = {c.tag: c.text for c in axis.findall('limit/*')}
        sub(j, 'limit', effort=str((200000, 260000, 130000, 60000)[index]),
            velocity='2.5', **limits)
        parent = name

    sub(root, 'link', name='bucket_tip_link')
    joint('bucket', 'bucket_tip_link', [-.89, 0, -.536, 0, 0, 0])
    cam = robot.find("link[@name='swing']/sensor[@name='cab_camera']")
    if cam is not None:
        sub(root, 'link', name='cab_camera_link')
        sub(root, 'link', name='cab_camera_optical_frame')
        joint('swing', 'cab_camera_link', cam.findtext('pose').split())
        joint('cab_camera_link', 'cab_camera_optical_frame', [0, 0, 0, -pi/2, 0, -pi/2])
    return ET.tostring(root, encoding='unicode')
