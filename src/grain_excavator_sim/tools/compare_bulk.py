"""Compare bulk_bucket against matched experimental or offline reference data."""
import argparse

import numpy as np


POSE = ('pin_x_m', 'pin_z_m', 'pitch_deg')
MEASURES = ('fx_N', 'fz_N', 'my_Nm', 'held_kg', 'release_kg_s')


def read(path):
    data = np.atleast_1d(np.genfromtxt(path, names=True, delimiter=','))
    for field in ('time_s', *POSE):
        if field not in data.dtype.names or not np.isfinite(data[field]).all():
            raise ValueError(f'{path}: missing or invalid {field}')
    if len(data) < 2 or np.any(np.diff(data['time_s']) <= 0):
        raise ValueError(f'{path}: need at least two strictly increasing times')
    return data


def compare(sim, ref):
    """Interpolate the simulation at reference timestamps, without extrapolation."""
    t = ref['time_s']
    if t[0] < sim['time_s'][0] or t[-1] > sim['time_s'][-1]:
        raise ValueError('reference extends beyond simulation')

    def residual(field):
        err = np.interp(t, sim['time_s'], sim[field]) - ref[field]
        if not np.isfinite(err).all():
            raise ValueError(f'non-finite values in {field}')
        return err

    for field, tolerance in zip(POSE, (.001, .001, .1)):
        if np.max(np.abs(residual(field))) > tolerance:
            raise ValueError(f'unmatched trajectory in {field}')
    result = {}
    for field in MEASURES:
        if field in ref.dtype.names and field in sim.dtype.names:
            err = residual(field)
            result[field] = (np.mean(err), np.sqrt(np.mean(err**2)), np.max(np.abs(err)))
    if not result:
        raise ValueError('no common measurement columns')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('simulation')
    parser.add_argument('reference')
    args = parser.parse_args()
    try:
        result = compare(read(args.simulation), read(args.reference))
    except (ValueError, OSError) as error:
        parser.error(str(error))
    print('quantity,bias,rmse,max_abs_error')
    for name, values in result.items():
        print(name, *values, sep=',')
