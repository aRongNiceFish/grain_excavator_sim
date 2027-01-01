"""Observe at least one complete pass in a running ./demo.sh bulk scene."""
import argparse
from math import isfinite
from time import monotonic

import numpy as np
import rclpy
from control_msgs.msg import DynamicJointState
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64, String

from check_lidar import xyz


class Check:
    def __init__(self, node):
        self.phase = ''
        self.finished = False
        self.cycles = 0
        self.values = {}
        self.clouds = 0
        self.start = None
        self.max_error = 0.
        node.create_subscription(String, '/grain/phase', self.stage, 10)
        node.create_subscription(DynamicJointState, '/grain/hydraulics', self.pressure,
                                 qos_profile_sensor_data)
        node.create_subscription(PointCloud2, '/grain/site_points', self.cloud,
                                 qos_profile_sensor_data)
        for key in ('held_kg', 'airborne_kg', 'escaped_kg', 'balance_error_kg', 'drag_n',
                    'contact_force_n', 'contact_moment_nm', 'discharge_kg_s', 'delivered_m3'):
            prefix = '/autonomy/' if key == 'delivered_m3' else '/bulk/'
            node.create_subscription(Float64, prefix+key,
                                     lambda msg, field=key: self.scalar(field, msg.data), 10)

    def scalar(self, key, value):
        if not isfinite(value):
            raise ValueError(f'non-finite {key}')
        self.values[key] = value
        if key == 'balance_error_kg':
            self.max_error = max(self.max_error, abs(value))
            if self.max_error > 1.e-5:
                raise ValueError(f'mass drift {value} kg')
        if key == 'escaped_kg' and value > 1.e-6:
            raise ValueError('discharge outside hold')
        if self.start is not None:
            self.peaks[key] = max(value, self.peaks.get(key, 0.))

    def pressure(self, msg):
        if self.phase in ('insert', 'scoop', 'floor_trim', 'floor_pull'):
            row = msg.interface_values[msg.joint_names.index('arm_joint')]
            p = dict(zip(row.interface_names, row.values))
            self.scalar('arm_mpa', max(p['pressure_a_pa'], p['pressure_b_pa'])/1.e6)

    def cloud(self, msg):
        points = xyz(msg)
        # Project an observed patch of the working pile in world coordinates.
        x, y, z = points.T
        patch = z[(x > 3.) & (x < 4.8) & (abs(y) < .7) & (z < .75)]
        if len(patch) >= 10:
            self.clouds += 1
            self.values['median_z'] = float(np.median(patch))

    def stage(self, msg):
        if msg.data == self.phase:
            return
        self.phase = msg.data
        if self.phase == 'stopped':
            raise RuntimeError('autonomous excavation stopped')
        if self.phase == 'pre_dig' and 'delivered_m3' in self.values:
            self.start = self.values['delivered_m3']
            self.frames = self.clouds
            self.peaks = {}
        if self.phase == 'scan' and self.start is not None:
            delta = self.values['delivered_m3'] - self.start
            for key in ('drag_n', 'contact_force_n', 'contact_moment_nm', 'discharge_kg_s',
                        'arm_mpa', 'held_kg', 'airborne_kg'):
                if self.peaks.get(key, 0.) <= 0:
                    raise RuntimeError(f'missing positive {key}')
            if delta <= 0 or self.clouds == self.frames or 'balance_error_kg' not in self.peaks:
                raise RuntimeError('missing delivery, usable terrain scan or mass feedback')
            self.cycles += 1
            print(f"pass {self.cycles}   peak load {self.peaks['held_kg']:.2f} kg   "
                  f"contact {self.peaks['contact_force_n']:.1f} N   "
                  f"moment {self.peaks['contact_moment_nm']:.1f} Nm   "
                  f"outflow {self.peaks['discharge_kg_s']:.1f} kg/s   "
                  f"drag {self.peaks['drag_n']:.1f} N   arm {self.peaks['arm_mpa']:.2f} MPa   "
                  f"B +{delta:.4f} m³   observed median Z {self.values['median_z']:.3f} m   "
                  f"max mass error {self.max_error:.2e} kg", flush=True)
            self.start = None
        if self.phase == 'done':
            self.finished = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--passes', type=int, default=1)
    parser.add_argument('--timeout', type=float, default=300.)
    args = parser.parse_args()
    if args.passes < 1 or not (0 < args.timeout < float('inf')):
        parser.error('positive pass count and timeout required')
    rclpy.init()
    node = rclpy.create_node('check_bulk_transfer')
    try:
        check = Check(node)
        end = monotonic()+args.timeout
        while check.cycles < args.passes:
            if monotonic() >= end or check.finished:
                raise RuntimeError('not enough full passes observed. Start the check before pre_dig.')
            rclpy.spin_once(node, timeout_sec=.25)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
