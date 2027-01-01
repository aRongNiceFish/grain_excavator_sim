"""Check the offline reference interfaces without requiring a Gazebo server."""
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from compare_bulk import compare, read


def run_csv(target, tmp_path):
    path = tmp_path / (target + '.csv')
    with path.open('w') as output:
        subprocess.run([str(Path.cwd() / target)], stdout=output, check=True)
    return path


def test_bucket_reference(tmp_path):
    sim = read(run_csv('bulk_bucket', tmp_path))
    assert np.max(np.abs(sim['mass_error_kg'])) < 1.e-6
    assert np.max(sim['held_kg']) > 0.
    assert sim['held_kg'][-1] < .01 and sim['airborne_kg'][-1] < .01
    assert sim['contact_work_J'][-1] < 0.
    # Steady sweep, excluding the initial loading and final curl transients.
    sweep = sim['fx_N'][20:200]
    assert np.max(np.abs(np.diff(sweep))) < 30.
    assert np.max(sim['release_kg_s']) > 0.
    # Synthetic offsets exercise the comparator, not the physical model.
    sparse = sim[::5].copy()
    sparse['held_kg'] += 2.
    assert compare(sim, sparse)['held_kg'] == pytest.approx((-2., 2., 2.))
    for key in ('time_s', 'pin_x_m', 'pitch_deg'):
        wrong = sparse.copy()
        wrong[key][-1] += 1.
        with pytest.raises(ValueError):
            compare(sim, wrong)


def test_refinement_sweep(tmp_path):
    rows = np.genfromtxt(run_csv('bulk_benchmark', tmp_path), names=True,
                         delimiter=',', dtype=None, encoding='utf8')
    assert len(rows) == 126
    assert np.max(rows['max_mass_error_kg']) < 1.e-6
    assert np.min(rows['settle_s']) > 0.
    pour = rows[np.isin(rows['case'], ['point', 'disk'])]
    assert len(pour) == 72
    assert np.max(np.abs(pour['flank_deg'] - 25.)) < .5
    for dx in np.unique(rows['dx_m']):
        for dt in np.unique(rows['dt_s']):
            subset = rows[(rows['dx_m'] == dx) & (rows['dt_s'] == dt)]
            square = subset[subset['case'] == 'square']
            assert set(square['angle_deg']) == {0., 22.5, 45.}
            assert np.ptp(square['runout_m']) <= .10
            assert np.ptp(square['flank_deg']) <= .5
