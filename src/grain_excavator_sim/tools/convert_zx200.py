"""Offline conversion of the pinned ZX200 HD asset (see meshes/NOTICE).

Usage: python3 tools/convert_zx200.py /path/to/zx200_hd.glb
Requires numpy and scipy only when rebuilding the checked-in meshes.
"""
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import struct
import sys

import numpy as np
from scipy.spatial.transform import Rotation

OUT = Path(__file__).resolve().parents[1] / 'meshes'
SHA = '4d6b73dcc8fd9330cee91022f612ce611c0ec720d010925420e93fad5bb83fe2'
# Map Blender surface slots to a small palette for Gazebo Classic.
SLOTS = ('frame orange steel steel wear bucket bucket black black yellow black white '
         'orange glass cab black frame frame white yellow blue green red red track steel').split()


def write_stl(name, triangles):
    normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-12
    data = np.zeros(valid.sum(), dtype=[('normal', '<3f'), ('verts', '<9f'), ('attr', '<H')])
    data['normal'] = normals[valid]/lengths[valid, None]
    data['verts'] = triangles[valid].reshape(-1, 9)
    with (OUT / (name+'.stl')).open('wb') as f:
        f.write(struct.pack('<80sI', b'Converted for grain_excavator_sim - see NOTICE', len(data)))
        data.tofile(f)


def align(x, z, length, width=.75, depth=.75):
    # Bring the child's pin onto the local +X axis of the simulated link.
    rot = Rotation.from_euler('y', np.arctan2(z, x)).as_matrix()
    return np.diag([length/np.hypot(x, z), width, depth]) @ rot


def convert(path):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != SHA:
        raise ValueError('Expected the specific zx200_hd.glb version listed in NOTICE')
    end = 20 + struct.unpack_from('<I', raw, 12)[0]
    doc = json.loads(raw[20:end])
    nodes = {n['name']: n for n in doc['nodes']}

    def read(index):
        a = doc['accessors'][index]
        view = doc['bufferViews'][a['bufferView']]
        offset = end+8+view['byteOffset']+a.get('byteOffset', 0)
        dtype = {5123: '<u2', 5125: '<u4', 5126: '<f4'}[a['componentType']]
        count = a['count'] * (3 if a['type'] == 'VEC3' else 1)
        return np.frombuffer(raw, dtype, count, offset).reshape(-1, 3)

    def export(group, prefix, matrix, origin=(0, 0, 0), single=None):
        parts = defaultdict(list)
        for index in nodes[group]['children']:
            n = doc['nodes'][index]
            if 'mesh' not in n:
                continue
            rot = Rotation.from_quat(n.get('rotation', [0, 0, 0, 1]))
            for p in doc['meshes'][n['mesh']]['primitives']:
                v = rot.apply(read(p['attributes']['POSITION'])) + n.get('translation', 0)
                v = (v-origin) @ matrix.T
                material = single or SLOTS[p['material']]
                parts[material].append(v[read(p['indices'])])
        for material, triangles in parts.items():
            write_stl(prefix+'_'+material, np.concatenate(triangles))

    scale = 1.38/(1.1206+.72492)
    export('track_link', 'tracks', np.eye(3)*scale)
    export('body_link', 'swing', np.eye(3)*scale, nodes['boom_link']['translation'])
    export('boom_link', 'boom', align(4.83998, 3.00227, 3.65))
    export('arm_link', 'arm', align(1.91546, 2.17374, 2.85))
    bucket = np.diag([.94, 1.30, .48]) @ Rotation.from_euler('y', np.pi-.175).as_matrix()
    export('bucket_link', 'bucket', bucket)
    # Unit spans along +X. The visual plugin fits each part between moving pins.
    for name, x, z, pin, barrel, rod in [
            ('boom', .3425, .9395, 2.73, 1.94, 1.60),
            ('arm', .9486, .3165, 1.70, 1.75, 1.72),
            ('bucket', .6761, .7368, 2.16, 1.54, 1.35)]:
        unit = np.array([x, 0, z])/np.hypot(x, z)
        export(name+'_barrel', name+'_barrel', align(x, z, 1/barrel), single='orange')
        export(name+'_rod', name+'_rod', align(x, z, 1/rod), unit*(pin-rod), 'steel')
    export('guide_link', 'guide', align(-.338, -.448, 1), single='orange')
    export('side_link', 'side', align(-.328, .482, 1), single='orange')


def grain_cluster():
    # A single shared mesh of tapered, individually oriented kernels.
    rng = np.random.default_rng(42)
    kernels = []
    for i in range(38):
        z = 1-2*(i+.5)/38
        r = np.sqrt(1-z*z)
        phi = i*2.399963
        center = .76*np.array([r*np.cos(phi), r*np.sin(phi), z])
        rings = []
        for t in (-1, -.55, .15, .70, 1):
            w = np.sqrt(1-t*t)*(1+.18*t)
            rings.append([[.36*t, .23*w*np.cos(a), .20*w*np.sin(a)]
                          for a in np.arange(7)*2*np.pi/7])
        points = np.array(rings) @ Rotation.random(random_state=rng).as_matrix() + center
        for a, b in zip(points, points[1:]):
            for k in range(7):
                kernels.extend([[a[k-1], a[k], b[k]], [b[k], b[k-1], a[k-1]]])
    write_stl('grain', np.array(kernels))


if __name__ == '__main__':
    convert(Path(sys.argv[1]))
    grain_cluster()
