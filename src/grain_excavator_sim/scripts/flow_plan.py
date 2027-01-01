"""Time the cubic trajectory against valve and pump flow at the scaled pins."""
from math import cos, sin, ceil
import numpy as np
from third_party import hydraulics as zx


# Only the geometry changes. Keep the upstream areas and valve data intact.
def linkage():
    pins = {
        'boom': (('house', .472, -.357), ('boom', 1.7269, .7312)),
        'arm': (('boom', 2.1816, .8777), ('stick', -.7768, .2558)),
        'bucket': (('stick', .3797, .503), None),
    }
    for key, pair in pins.items():
        zx.CYLINDERS[key] = (*zx.CYLINDERS[key][:5], *pair)
    zx.GUIDE_PIN, zx.SIDE_PIN = ('stick', 2.4116, .0438), ('bucket', .3933, -.2316)
    zx.GUIDE_LEN, zx.SIDE_LEN = .48, .50

    def pitch(p, angle):
        x, y, z = p
        return np.array([x*cos(angle)+z*sin(angle), y, z*cos(angle)-x*sin(angle)])

    def frames(q):
        _, boom, arm, bucket = q
        elbow = pitch((3.65, 0, 0), boom)
        wrist = elbow+pitch((2.85, 0, 0), boom+arm)
        return {'house': (np.zeros(3), 0.), 'boom': (np.zeros(3), boom),
                'stick': (elbow, boom+arm), 'bucket': (wrist, boom+arm+bucket)}

    return zx.Linkage(frames, pitch)


def retime(steps):
    geometry = linkage()
    previous = np.array(steps[0][2])
    timed = []
    for name, duration, target in steps:
        delta = np.array(target)-previous
        needed = 0.
        # Velocity for a one-second zero-endpoint-velocity Hermite segment.
        for t in np.linspace(0., 1., 41):
            q = previous+delta*t*t*(3-2*t)
            dq = delta*6*t*(1-t)
            _, _, jac = geometry.state(q)
            total = abs(dq[0])*zx.SWING_DISP
            needed = max(needed, total/zx.SWING_FLOW)
            for key, speed in zip(zx.CYLINDERS, dq[1:]*jac):
                side = int(speed < 0.)
                flow = abs(speed)*zx.area(key)[side]
                needed = max(needed, flow/zx.CYLINDERS[key][4][side])
                total += flow
            needed = max(needed, total/zx.PUMP_FLOW)
        # Reserve 15 percent of rated flow for feedback corrections.
        timed.append((name, max(duration, ceil(100*needed/.85)/100), target))
        previous = np.array(target)
    return timed
