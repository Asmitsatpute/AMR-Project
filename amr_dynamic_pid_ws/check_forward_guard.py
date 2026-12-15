"""Offline scan replay only; never connects to hardware."""
from collections import Counter
import sys
import numpy as np
from src.amr_serial.forward_guard import check_scan

angles = np.linspace(-np.pi, np.pi, 720, endpoint=False)
r = np.full(angles.shape, 3.)
assert check_scan(r, angles, 0., 2.)[0] == 'PASS'
assert check_scan(r, angles, .4, .70)[0] == 'STALE'
assert check_scan(r*float('inf'), angles, 0., .70) == ('SCAN_LOSS', None)
r[np.abs(angles) < .08] = np.inf
assert check_scan(r, angles, 0., 2.)[0] == 'SPARSE_FRONT'
r[360] = .39
assert check_scan(r, angles, 0., .70)[0] == 'OBSTACLE'
for name in sys.argv[1:]:
    with np.load(name) as d:
        a = np.deg2rad(d['a'])
        for margin in (2., .70):
            reasons = Counter(check_scan(x,a,0.,margin)[0] for x in d['r'])
            print(name,margin,dict(reasons))
            if name.startswith('box-rescan-'):
                assert reasons['OBSTACLE'] == len(d['r'])
            if name.startswith('box-removed-'):
                assert reasons['SPARSE_FRONT'] == len(d['r'])
print('PASS')
