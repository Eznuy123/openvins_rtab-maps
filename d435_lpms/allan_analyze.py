#!/usr/bin/env python3
"""Allan-variance analysis of the recorded static LPMS-IG1 data.

Fits, per axis:
  - white noise density  sigma_N  [unit/sqrt(Hz)]   from the tau^-0.5 region
  - bias random walk     sigma_RW [unit/s^2 ... ]  from the tau^+0.5 region
Writes the numbers into the OpenVINS imu chain yaml units.

Usage: python3 allan_analyze.py [csv_path]
"""
import math
import sys

CSV = sys.argv[1] if len(sys.argv) > 1 else '/home/yunze/open_vins/d435_lpms/allan_imu_record.csv'

rows = []
with open(CSV) as f:
    next(f)
    for line in f:
        parts = line.strip().split(',')
        if len(parts) < 8:
            continue
        rows.append((float(parts[1]), [float(x) for x in parts[2:8]]))  # (stamp, [wx wy wz ax ay az])

N = len(rows)
t0, t1 = rows[0][0], rows[-1][0]
dur = t1 - t0
tau0 = dur / (N - 1)
print('samples: %d, duration %.1f s, sample period %.5f s' % (N, dur, tau0))

# strip the first 30 s (driver warm-up / clock settle)
cut = 0
while cut < N and rows[cut][0] - t0 < 30.0:
    cut += 1
rows = rows[cut:]
N = len(rows)
t0 = rows[0][0]
dur = rows[-1][0] - t0
print('after 30 s warm-up strip: %d samples, %.1f s' % (N, dur))

AXES = {'gyro': (0, 3, 'rad/s', 'gyroscope_noise_density', 'gyroscope_random_walk'),
        'accel': (3, 6, 'm/s^2', 'accelerometer_noise_density', 'accelerometer_random_walk')}

for name, (off, end_, unit, key_n, key_rw) in AXES.items():
    data = [r[1][off:end_] for r in rows]
    # cluster averages for log-spaced tau
    taus, adeves = [], []
    max_m = max(4, N // 6)
    m = 1
    while m <= max_m:
        k = N // m
        if k < 4:
            break
        for ax in range(3):
            pass
        # compute per-axis ADEV at this tau
        adevs_ax = []
        for ax in range(3):
            avgs = []
            for j in range(k):
                seg = data[j * m:(j + 1) * m]
                avgs.append(sum(s[ax] for s in seg) / m)
            s2 = sum((avgs[j + 1] - avgs[j]) ** 2 for j in range(k - 1)) / (2.0 * (k - 1))
            adevs_ax.append(math.sqrt(s2))
        taus.append(m * tau0)
        adeves.append(adevs_ax)
        m = max(m + 1, int(m * 1.25))

    # fit white noise (tau < 2 s): log(adev) = log(sigma) - 0.5*log(tau)
    xs = [math.log(t) for t, _ in zip(taus, [0] * len(taus)) if t <= 2.0]
    xs_idx = [i for i, t in enumerate(taus) if t <= 2.0]
    if len(xs_idx) >= 3:
        lx = [math.log(taus[i]) for i in xs_idx]
        ly = [math.log(adeves[i][0]) for i in xs_idx]  # use axis 0 for the fit slope
        n = len(lx)
        sx, sy = sum(lx), sum(ly)
        sxx = sum(x * x for x in lx)
        sxy = sum(x * y for x, y in zip(lx, ly))
        slope = (n * sxy - sx * sy) / (n * sxx - sx * sx)
        intercept = (sy - slope * sx) / n
        sigma_n0 = math.exp(intercept)
    else:
        slope, sigma_n0 = -0.5, adeves[0][0] * math.sqrt(taus[0])

    # fit random walk (tau > 30% of duration): log(adev) = log(R/sqrt(3)) + 0.5*log(tau)
    xs_idx = [i for i, t in enumerate(taus) if t >= 0.3 * dur]
    if len(xs_idx) >= 3:
        lx = [math.log(taus[i]) for i in xs_idx]
        ly = [math.log(adeves[i][0]) for i in xs_idx]
        n = len(lx)
        sx, sy = sum(lx), sum(ly)
        sxx = sum(x * x for x in lx)
        sxy = sum(x * y for x, y in zip(lx, ly))
        slope_rw = (n * sxy - sx * sy) / (n * sxx - sx * sx)
        intercept_rw = (sy - slope_rw * sx) / n
        sigma_rw0 = math.exp(intercept_rw) * math.sqrt(3.0)
    else:
        slope_rw, sigma_rw0 = 0.5, float('nan')

    print('\n=== %s (%s) ===' % (name, unit))
    print('white-noise fit slope: %.3f (ideal -0.5)' % slope)
    print('random-walk fit slope: %.3f (ideal +0.5)' % slope_rw)
    # per-axis noise density from the tau<=2s region: sigma_ax = adev_ax(tau) * sqrt(tau), averaged
    nd = []
    for ax in range(3):
        vals = [adeves[i][ax] * math.sqrt(taus[i]) for i in xs_idx] if xs_idx else [adeves[0][ax] * math.sqrt(taus[0])]
        nd.append(sum(vals) / len(vals))
    print('noise density per axis: [%s] %s/sqrt(Hz)' % (', '.join('%.4g' % v for v in nd), unit))
    print('  -> %s: [ %.4g, %.4g, %.4g ]' % (key_n, *nd))
    rw = [sigma_rw0 * math.exp(0)] * 3  # scalar fit for axis 0; per-axis long-region fit below
    # per-axis random walk from the long region
    rw_ax = []
    for ax in range(3):
        if len(xs_idx) >= 3:
            ly = [math.log(adeves[i][ax]) for i in xs_idx]
            n = len(lx)
            sx2 = sum(math.log(taus[i]) for i in xs_idx)
            sxx2 = sum(math.log(taus[i]) ** 2 for i in xs_idx)
            sxy2 = sum(math.log(taus[i]) * ly[j] for j, i in enumerate(xs_idx))
            sy2 = sum(ly)
            sl = (n * sxy2 - sx2 * sy2) / (n * sxx2 - sx2 * sx2)
            ic = (sy2 - sl * sx2) / n
            rw_ax.append(math.exp(ic) * math.sqrt(3.0))
        else:
            rw_ax.append(float('nan'))
    print('random walk per axis:  [%s] %s/sqrt(s)^(3/2)' % (', '.join('%.4g' % v for v in rw_ax), unit))
    print('  -> %s: [ %.4g, %.4g, %.4g ]' % (key_rw, *rw_ax))
    print('ADEV table (tau s | adev x y z):')
    for i, t in enumerate(taus):
        print('  %8.2f | %s' % (t, ' '.join('%.4g' % v for v in adeves[i])))
