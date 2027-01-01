"""Check the four physical reference panels in a running ./demo.sh lidar scene."""
from collections import defaultdict
from time import monotonic

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

# Inner face of each vertical panel in world coordinates. No CAD geometry
# or Gazebo model state is passed to the fusion node.
TARGETS = {
    'front': (0, 6.5, 1.2, 2.0), 'left': (1, 6.5, -.8, 3.0),
    'rear': (0, -6.5, 0., 4.0), 'right': (1, -6.5, .5, 5.0),
}
TOPICS = {
    'raw': '/autonomy/fused_raw',
    'site': '/grain/site_points', 'floor': '/autonomy/ground_points',
    'objects': '/autonomy/non_ground_points', 'cells': '/autonomy/occupied_voxels',
    'raised': '/autonomy/above_ground_voxels',
    **{side: '/autonomy/non_ground_points/'+side for side in TARGETS},
}


def xyz(msg):
    if msg.header.frame_id != 'world' or not msg.width or not msg.height:
        raise ValueError('Expected a nonempty world cloud')
    offsets = {field.name: field.offset for field in msg.fields}
    return np.stack([np.ndarray((msg.height, msg.width), np.float32, buffer=msg.data,
                                offset=offsets[k], strides=(msg.row_step, msg.point_step))
                     for k in 'xyz'], axis=-1).reshape(-1, 3)


def verify(batch, report):
    points = {name: xyz(msg) for name, msg in batch.items()}
    site, cells = points['site'], points['cells']
    # The reference scene has a level floor, no underground surfaces and
    # no object taller than the right panel. Check before floor correction.
    raw_z = points['raw'][:, 2]
    if (not np.isfinite(raw_z).all() or raw_z.min() < -.015 or
            raw_z.max() > 5.05 or np.mean(np.abs(raw_z) < .015) < .5):
        raise ValueError(f'Unexpected raw height range [{raw_z.min()}, {raw_z.max()}]')
    if np.any((site[:, 2] > .60) & (np.abs(site[:, :2]).max(axis=1) < 6.3)):
        raise ValueError('Unexpected elevated points near the parked machine')
    floor = np.abs(site[:, 2]) < .005
    for name, expected in [('floor', site[floor]), ('objects', site[~floor]),
                           ('raised', cells[cells[:, 2] > 0])]:
        if not np.array_equal(points[name], expected):
            raise ValueError(f'{name} does not match the complete cloud')
    if report:
        print(f'raw Z={raw_z.min():.4f}..{raw_z.max():.4f} m')
        print(f"site={len(site)}, floor={floor.sum()}, non-ground={(~floor).sum()}, "
              f"above-ground voxels={len(points['raised'])}")
    for side, (axis, face, center, height) in TARGETS.items():
        for name in (side, 'objects', 'raised'):
            cloud = points[name]
            mask = ((np.abs(cloud[:, axis]-face) < .06) &
                    (np.abs(cloud[:, 1-axis]-center) < 1.26))
            z = cloud[mask, 2]
            if (len(z) < 40 or not 0. <= z.min() <= .30 or abs(z.max()-height) > .30 or
                    len(np.unique(np.floor(z*10))) < 8):
                raise ValueError(f'{side} panel failed in {TOPICS[name]} ({len(z)} points)')
            if report and name == side:
                print(f'{side:5}  {len(z):4} hits  Z={z.min():.3f}..{z.max():.3f} m  '
                      f'target={height:.1f} m')


def main():
    rclpy.init()
    node = rclpy.create_node('check_lidar_panels')
    pending = defaultdict(dict)
    frames = []

    def receive(name, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        pending[stamp][name] = msg
        if len(pending[stamp]) == len(TOPICS):
            batch = pending.pop(stamp)
            verify(batch, report=not frames)
            frames.append((stamp, monotonic()))
        while len(pending) > 8:
            del pending[min(pending)]

    try:
        for name, topic in TOPICS.items():
            node.create_subscription(PointCloud2, topic, lambda msg, k=name: receive(k, msg),
                                     qos_profile_sensor_data)
        deadline = monotonic()+90
        while len(frames) < 10:
            if monotonic() > deadline:
                raise TimeoutError('Missing synchronized clouds. Start ./demo.sh lidar first.')
            rclpy.spin_once(node, timeout_sec=.2)
        sim = frames[-1][0]-frames[0][0]
        wall = frames[-1][1]-frames[0][1]
        print(f'{len(frames)} batches, {(len(frames)-1)/sim:.2f} Hz in simulation, '
              f'{(len(frames)-1)/wall:.2f} Hz wall clock, sim/wall={sim/wall:.2f}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
