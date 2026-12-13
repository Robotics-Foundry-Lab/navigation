#!/usr/bin/env python3
"""Summarize navigation runs recorded by entrypoint.sh in navigation/run_logs/.

  python3 tools/summarize_runs.py            # the last 5 runs
  python3 tools/summarize_runs.py -n 20      # the last 20 runs
  python3 tools/summarize_runs.py run_logs/0007_*   # specific runs

Times are uptime seconds since boot (the wall clock is wrong when the robot booted offline).
"""
import argparse
import csv
import glob
import os
import re

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'run_logs')
STALL_S = 2.0  # a 1 Hz sample arriving later than this means the system stalled

# (label, regex) counted in launch.log
EVENTS = [
    ('goals started', r'Begin navigating'),
    ('goals succeeded', r'Goal succeeded'),
    ('goals failed', r'Goal failed'),
    ('controller patience exceeded', r'Controller patience exceeded'),
    ('robot pose transform failed', r'Unable to transform robot pose'),
    ('no valid trajectories', r'No valid trajectories'),
    ('lifecycle heartbeat lost', r'CRITICAL FAILURE'),
    ('VSLAM tracking lost', r'Visual tracking is lost'),
    ('camera USB watchdog', r'uvc streamer watchdog'),
    ('EKF missed rate', r'Failed to meet update rate'),
    ('process died', r'process has died'),
]
KERNEL = r'oom|out of memory|throttl|over.?current|under.?volt|brown|usb .*(reset|disconnect)|xhci|hung task'
LINE = re.compile(r'^\S+ up=([\d.]+) (.*)$')


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def read_meta(d):
    meta = {}
    for line in open(os.path.join(d, 'meta.txt'), errors='replace'):
        if '=' in line:
            k, v = line.split('=', 1)
            meta[k.strip()] = v.strip()
    return meta


def summarize_launch(path):
    counts = {label: 0 for label, _ in EVENTS}
    first = last = None
    clean = False
    hash_max = 0
    costmap = ''
    last_lines = []
    for raw in open(path, errors='replace'):
        m = LINE.match(raw)
        if not m:
            continue
        up, text = float(m.group(1)), m.group(2)
        first = up if first is None else first
        last = up
        for label, rx in EVENTS:
            if re.search(rx, text):
                counts[label] += 1
        if text.startswith('ENTRYPOINT END:'):  # written by entrypoint.sh when ros2 launch exits
            clean = text
        h = re.search(r'hash capacity from \d+ to (\d+)', text)
        if h:
            hash_max = max(hash_max, int(h.group(1)))
        c = re.search(r'global_costmap.*Resizing costmap to (\d+ X \d+)', text)
        if c:
            costmap = c.group(1)
        last_lines = (last_lines + [f'{up:9.1f} {text[:170]}'])[-5:]
    return dict(counts=counts, first=first, last=last, clean=clean, hash_max=hash_max,
                costmap=costmap, last_lines=last_lines)


def summarize_stats(path):
    rows = list(csv.DictReader(open(path, errors='replace')))
    rows = [r for r in rows if f(r.get('uptime')) is not None]
    if not rows:
        return None

    def col(name):
        return [v for v in (f(r.get(name)) for r in rows) if v is not None]

    def mn(name):
        v = col(name)
        return min(v) if v else None

    def mx(name):
        v = col(name)
        return max(v) if v else None

    stalls = [(f(r['uptime']), f(r['gap_s'])) for r in rows if (f(r.get('gap_s')) or 0) > STALL_S]
    oc = {k: (mx(k) or 0) - (mn(k) or 0) for k in ('oc1', 'oc2', 'oc3')}
    return dict(
        rows=rows, stalls=stalls, oc=oc,
        mem_avail_min=mn('mem_avail_mb'), swap_max=mx('swap_used_mb'),
        cpu_mhz_max_min=mn('cpu_mhz_max'), temp_tj_max=mx('temp_tj'), gpu_pct_max=mx('gpu_pct'),
        vdd_in_min=mn('vdd_in_mv'), vin4_min=mn('vin4_mv'), vin4_max=mx('vin4_mv'), vin4_ma_max=mx('vin4_ma'),
        last_up=f(rows[-1]['uptime']),
    )


def kernel_events(path, since):
    out = []
    for line in open(path, errors='replace'):
        m = re.match(r'^\[\s*([\d.]+)\]\s*(.*)', line)
        if m and float(m.group(1)) >= since and re.search(KERNEL, m.group(2), re.I):
            out.append(f'{float(m.group(1)):9.1f} {m.group(2)[:150]}')
    return out


def fmt(v, unit='', nd=0):
    return '-' if v is None else f'{v:.{nd}f}{unit}'


def report(d):
    name = os.path.basename(d.rstrip('/'))
    print(f'=== {name}')
    if not os.path.exists(os.path.join(d, 'meta.txt')):
        print('  (no meta.txt)')
        return
    meta = read_meta(d)
    start = f(meta.get('uptime_start')) or 0.0
    print(f"  USE_VSLAM={meta.get('USE_VSLAM', '')}  boot {meta.get('boot_id', '')[:8]}  started at uptime {start:.0f} s")

    L = summarize_launch(os.path.join(d, 'launch.log')) if os.path.exists(os.path.join(d, 'launch.log')) else None
    S = summarize_stats(os.path.join(d, 'stats.csv')) if os.path.exists(os.path.join(d, 'stats.csv')) else None

    if L and L['first'] is not None:
        dur = L['last'] - L['first']
        end = (L['clean'][len('ENTRYPOINT END: '):] if L['clean']
               else 'ENDED WITHOUT SHUTDOWN (power cut, freeze or SIGKILL)')
        print(f'  duration {dur / 60:.1f} min, {end}')
        print('  ' + ', '.join(f'{k} {v}' for k, v in L['counts'].items() if v))
        print(f"  nvblox hash max {L['hash_max'] or '-'}, global costmap last {L['costmap'] or '-'} cells")
    if S:
        print(f"  RAM available min {fmt(S['mem_avail_min'], ' MB')}, swap max {fmt(S['swap_max'], ' MB')}, "
              f"GPU max {fmt(S['gpu_pct_max'], '%')}, Tj max {fmt(S['temp_tj_max'], ' C', 1)}, "
              f"fastest CPU clock min {fmt(S['cpu_mhz_max_min'], ' MHz')}")
        # vin4 is the INA3221 shunt voltage of VDD_IN (uV, tracks its current), not a battery voltage
        print(f"  power: Jetson 5 V input (VDD_IN) min {fmt(S['vdd_in_min'], ' mV')}, "
              f"over-current events {sum(S['oc'].values()):.0f} {S['oc']} (robot battery not measured)")
        if S['stalls']:
            print(f"  STALLS (>{STALL_S:.0f} s between 1 Hz samples): "
                  + ', '.join(f'{gap:.1f} s at {up:.0f}' for up, gap in S['stalls']))
            worst_up = max(S['stalls'], key=lambda s: s[1])[0]
            print('  samples around the worst stall:')
            keys = ['uptime', 'gap_s', 'mem_avail_mb', 'swap_used_mb', 'cpu_pct', 'gpu_pct', 'cpu_mhz_max', 'vin4_mv', 'vin4_ma', 'temp_tj']
            print('    ' + ' '.join(f'{k:>12}' for k in keys))
            for r in S['rows']:
                if abs(f(r['uptime']) - worst_up) <= 6:
                    print('    ' + ' '.join(f'{r.get(k, ""):>12}' for k in keys))
        if L and L['last'] is not None and S['last_up'] is not None and not L['clean']:
            print(f"  last stats sample at {S['last_up']:.0f}, last log line at {L['last']:.0f}")
    bag = os.path.join(d, 'bag')
    if os.path.isdir(bag):
        size = sum(os.path.getsize(p) for p in glob.glob(os.path.join(bag, '*')))
        ok = os.path.exists(os.path.join(bag, 'metadata.yaml'))
        print(f"  bag {size / 1e6:.0f} MB{'' if ok else ' (not finalized: no metadata.yaml; mcap recover may help)'}")
    if os.path.exists(os.path.join(d, 'kernel.log')):
        k = kernel_events(os.path.join(d, 'kernel.log'), start)
        if k:
            print(f'  kernel ({len(k)}):')
            for line in k[-10:]:
                print('    ' + line)
    if L and not L['clean']:
        print('  last log lines:')
        for line in L['last_lines']:
            print('    ' + line)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='*', help='run directories (default: the last -n runs)')
    ap.add_argument('-n', type=int, default=5)
    a = ap.parse_args()
    runs = a.runs or sorted(glob.glob(os.path.join(ROOT, '[0-9][0-9][0-9][0-9]_*')))[-a.n:]
    if not runs:
        print(f'no runs in {os.path.normpath(ROOT)}')
    for d in runs:
        report(d)


if __name__ == '__main__':
    main()
