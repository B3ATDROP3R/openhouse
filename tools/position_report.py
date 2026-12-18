"""Summarize held-out optical frames, excluding calibration, outages and resets."""
import csv
from collections import defaultdict
import sys
from math import dist
import numpy as np


def report(path):
    results = defaultdict(list)
    samples = aligned = 0
    with open(path) as stream:
        for row in csv.DictReader(stream):
            samples += 1
            aligned += int(row['quest'])
            age = float(row['age_s'])
            if row['optical'] != '1' or age < .05 or age >= 3:
                continue
            def point(key):
                return [float(row[key+'_'+axis]) for axis in 'xyz']
            band = '<0.45s' if age <= .45 else '0.45-3s'
            group = (row['serial'], row['role'], band, row['quest'])
            for method in ('hold','coast','imu','head','body'):
                if row[method+'_x'] and (method != 'body' or row['role'] != 'unknown'):
                    results[group+(method,)].append(100*dist(point('lh'),point(method)))
    print(f'{samples} rows, {aligned} with aligned headset displacement')
    print('device role interval quest method frames median_cm p95_cm')
    for key, errors in sorted(results.items()):
        print(*key, len(errors), *np.round(np.percentile(errors,[50,95]),2))


if __name__ == '__main__':
    report(sys.argv[1])
