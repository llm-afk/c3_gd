"""Offline supervised thermal calibration. No CAN or flashing operations."""
import argparse
import csv
import hashlib
import json
import math
import random
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import NamedTuple

HERE = Path(__file__).resolve().parent
AXIS = HERE.parents[1] / '2.Firmware/c3_app/axis'


class Point(NamedTuple):
    t_s: float
    id_a: float
    iq_a: float
    motor_c: float
    winding_ref_c: float
    rs_abs_c: float = math.nan  # fresh independent absolute resistance measurement only

    i2_avg_a2: float = math.nan  # interval ending at this timestamp

    def interval_i2(self, previous):
        return self.i2_avg_a2 if math.isfinite(self.i2_avg_a2) else previous.id_a**2 + previous.iq_a**2


def read_run(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    points = []
    for n, row in enumerate(rows, 2):
        p = Point(*(float(row[k]) for k in Point._fields[:5]),
                  float(row['rs_abs_c']) if row.get('rs_abs_c') else math.nan)
        if not all(map(math.isfinite, p[:5])) or math.isinf(p.rs_abs_c):
            raise ValueError(f'{path}:{n} invalid sample')
        if points and not 0 < p.t_s - points[-1].t_s <= .2000001:
            raise ValueError(f'{path}:{n} timestamps must increase, gap <= 200 ms')
        if row.get("i2_avg_a2"):
            mean = float(row["i2_avg_a2"])
            if not math.isfinite(mean) or mean < 0:
                raise ValueError(f'{path}:{n} invalid mean square current')
            p = p._replace(i2_avg_a2=mean)
        elif points and row.get("pdo_version") == "2":
            raise ValueError(f'{path}:{n} missing current interval')
        if row.get("pwm") == "0":
            p = p._replace(id_a=0.,iq_a=0.)
        points.append(p)
    if len(points) < 2:
        raise ValueError(f'{path}: insufficient samples')
    return points


def fit(runs):
    # Integrated 2 s segments reduce noise from differentiating temperature labels.
    xx = xy = yy = xz = yz = 0.
    windows = 0
    for points in runs:
        anchor = points[0]
        x = y = 0.
        for a, b in zip(points, points[1:]):
            dt = b.t_s - a.t_s
            x += dt * b.interval_i2(a) * (234.5 + a.winding_ref_c) / 259.5
            y += dt * (a.motor_c - a.winding_ref_c)
            if b.t_s - anchor.t_s < 2 - 1e-6:
                continue
            z = b.winding_ref_c - anchor.winding_ref_c
            xx += x*x
            xy += x*y
            yy += y*y
            xz += x*z
            yz += y*z
            windows += 1
            anchor = b
            x = y = 0.
    det = xx*yy - xy*xy
    if windows < 10 or not det > 1e-5*xx*yy:
        raise ValueError('Need independent heating and cooling segments')
    heat, cool = (xz*yy-yz*xy)/det, (yz*xx-xz*xy)/det
    if not (heat > 0 and 0 < cool < 5 and math.isfinite(heat)):
        raise ValueError('Nonphysical fit, check timing, labels and excitation')
    return heat, cool


def evaluate(points, exe, output):
    # The C process receives no ground-truth labels. Hold the preceding input for dt.
    lines = [f'{b.t_s-a.t_s} {b.interval_i2(a)} {a.motor_c} {b.rs_abs_c}\n'
             for a, b in zip(points, points[1:])]
    raw = subprocess.run([exe], input=''.join(lines), text=True, capture_output=True,
                         timeout=90, check=True)
    predicted = list(map(float, raw.stdout.splitlines()))
    errors = []
    with output.open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.writer(f)
        writer.writerow(['t_s', 'motor_c', 'winding_ref_c', 'prediction_c', 'error_c'])
        for p, pred in zip(points[1:], predicted, strict=True):
            err = pred-p.winding_ref_c
            errors.append(err)
            writer.writerow([p.t_s, p.motor_c, p.winding_ref_c, pred, err])
    return dict(mae_c=sum(map(abs, errors))/len(errors),
                peak_c=max(map(abs, errors)), max_under_c=max(0., -min(errors)),
                max_over_c=max(0., max(errors)))


def train(train_paths, test_paths, out, synthetic):
    out.mkdir(parents=True, exist_ok=True)
    runs = [read_run(p) for p in train_paths + test_paths]
    # Reject duplicate sessions even with a different path or changed timestamps.
    digests = [hashlib.sha256(repr([p[1:5] for p in rows]).encode()).hexdigest() for rows in runs]
    if len(set(digests)) != len(digests):
        raise ValueError('Duplicate session')
    n = len(train_paths)
    heat, cool = fit(runs[:n])
    source = 'synthetic' if synthetic else 'external-unverified'
    header = (f'// {source} | shadow inference only\n'
              'const axis_thermal_weights_t axis_thermal_weights = {'
              f'{heat:.9e}f, {cool:.9e}f}};\n')
    report = dict(source=source, heat_per_a2=heat, cooling_per_s=cool, tau_s=1/cool,
                  train=list(map(str, train_paths)), data_sha256=digests, validation=[])
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        (tmp/'candidate.h').write_text(header, encoding='ascii')
        exe = tmp/'replay.exe'
        gcc = shutil.which('gcc') or 'C:/msys64/ucrt64/bin/gcc.exe'
        subprocess.run([gcc, '-std=c11', '-O2', '-Wall', '-Werror', '-I', str(AXIS),
                        '-I', str(tmp), '-DC3_THERMAL_MODEL_HEADER="candidate.h"',
                        str(AXIS/'axis_thermal.c'), str(HERE/'thermal_replay.c'),
                        '-lm', '-o', str(exe)], check=True)
        for k, path in enumerate(test_paths):
            metrics = evaluate(runs[n+k], exe, out/f'validation_{k}.csv')
            report['validation'].append(dict(run=str(path), **metrics))
            print(path.name, {key: round(value, 3) for key, value in metrics.items()})
    (out/'report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf8')
    (out/'candidate.h').write_text(header, encoding='ascii')
    return report

def demo(out):
    # Two thermal masses, lagging sensor and measurement noise. No hardware.
    paths = []
    for j, name in enumerate(('steps','cycles','cooling','unseen','hot_restart')):
        path = out / (name+'.csv')
        paths.append(path)
        rng = random.Random(j)
        t = 0.
        ambient = 21+j
        winding = 100 if j==4 else ambient
        body = ntc = 50 if j==4 else ambient
        with path.open('w', newline='', encoding='utf8') as f:
            writer = csv.writer(f)
            writer.writerow(Point._fields[:6])
            for k in range(6001):
                t = k*.05
                current = ([0,25,40,0,20,0], [28,-12,30,0], [42,0,0,0],
                           [8,-32,0,24,12,0], [18,0,22,0,0])[j]
                iq = current[min(len(current)-1,k*len(current)//6000)]
                absolute = winding+rng.uniform(-1,1) if k%20==0 and 105<=t<=145 else ''
                writer.writerow([round(t,3),0,iq,ntc+rng.uniform(-.08,.08),
                                 winding+rng.uniform(-.03,.03),absolute])
                watts = 1.5*.0458*iq**2*(234.5+winding)/259.5
                flow = (winding-body)*1.2
                winding += .05*(watts-flow)/85
                body += .05*(flow-.75*(body-ambient))/340
                ntc += .05*(body-ntc)/2
    result = train(paths[:3],paths[3:],out,True)
    assert result['validation'][0]['mae_c'] < 3
    assert result['validation'][1]['max_under_c'] > 40


def align(capture, labels, output):
    # The temperature logger must already share the device timebase.
    with labels.open(encoding='utf-8-sig', newline='') as f:
        ref = [(float(r['t_s']), float(r['winding_ref_c'])) for r in csv.DictReader(f)]
    if (len(ref)<2 or not all(math.isfinite(t+v) for t,v in ref)
            or any(b[0]<=a[0] for a,b in zip(ref,ref[1:]))):
        raise ValueError('Invalid reference log')
    with capture.open(encoding='utf-8-sig', newline='') as f:
        data = list(csv.DictReader(f))
    result = []
    i = 0
    for row in data:
        t = float(row['t_s'])
        if t < ref[0][0] or t > ref[-1][0]:
            continue
        while ref[i+1][0] < t:
            i += 1
        a, b = ref[i],ref[i+1]
        if b[0]-a[0] > 2:
            raise ValueError('Reference gap > 2 s')
        row['winding_ref_c'] = a[1]+(b[1]-a[1])*(t-a[0])/(b[0]-a[0])
        result.append(row)
    if len(result)<2:
        raise ValueError('No overlapping samples')
    with output.open('x', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f,fieldnames=list(result[0]))
        writer.writeheader()
        writer.writerows(result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command',required=True)
    d = commands.add_parser('demo')
    d.add_argument('--out',type=Path,default=HERE/'results/thermal_demo')
    m = commands.add_parser('align')
    for field in ('capture','labels','output'):
        m.add_argument(field,type=Path)
    t = commands.add_parser('fit')
    for field in ('train','test'):
        t.add_argument('--'+field,nargs='+',type=Path,required=True)
    t.add_argument('--out',type=Path,required=True)
    args = parser.parse_args()
    if args.command=='align':
        align(args.capture,args.labels,args.output)
    elif args.command=='demo':
        args.out.mkdir(exist_ok=True,parents=True)
        demo(args.out)
    else:
        train(args.train,args.test,args.out,False)
