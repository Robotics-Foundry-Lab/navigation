#!/usr/bin/env python3
"""System sampler for one navigation run (started by entrypoint.sh, runs until the container stops).

Writes into the run directory:
  stats.csv  1 Hz: memory, swap, CPU/GPU load and clocks, temperatures, power rails, over-current events
             (vin4_mv/vin4_ma are INA3221 in4/curr4: in4 is channel 1's shunt voltage in uV, not a voltage rail)
  procs.log  every 10 s: the container processes with the most resident memory

Every line carries the uptime besides the wall clock, because the Jetson has no working RTC: without
network every boot starts at the same wall-clock time. A gap_s well above 1.0 means the whole system
stalled. All files in the run directory are fsynced every few seconds so a power cut loses little.
"""
import glob
import os
import subprocess
import sys
import time

INTERVAL = 1.0
PROCS_EVERY = 10
FSYNC_EVERY = 3

COLUMNS = [
    'wall', 'uptime', 'gap_s',
    'mem_avail_mb', 'mem_used_mb', 'swap_used_mb', 'load1',
    'cpu_pct', 'cpu_mhz_min', 'cpu_mhz_max', 'gpu_pct', 'gpu_mhz',
    'temp_cpu', 'temp_gpu', 'temp_tj',
    'vdd_in_mv', 'vdd_in_ma', 'vin4_mv', 'vin4_ma',
    'oc1', 'oc2', 'oc3',
]


def read(path, default=''):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return default


def find_first(pattern):
    hits = sorted(glob.glob(pattern))
    return hits[0] if hits else None


def hwmon_by_name(name):
    for d in glob.glob('/sys/class/hwmon/hwmon*'):
        if read(os.path.join(d, 'name')) == name:
            return d
    return None


INA = hwmon_by_name('ina3221')
OC = hwmon_by_name('soctherm_oc')
GPU_LOAD = find_first('/sys/devices/platform/bus@0/17000000.gpu/load') or find_first('/sys/devices/platform/gpu.0/load')
GPU_FREQ = find_first('/sys/devices/platform/bus@0/17000000.gpu/devfreq/*/cur_freq')
CPU_FREQS = sorted(glob.glob('/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq'))
THERMAL = {read(os.path.join(z, 'type')): os.path.join(z, 'temp')
           for z in glob.glob('/sys/class/thermal/thermal_zone*')}


def meminfo():
    m = {}
    for line in read('/proc/meminfo').splitlines():
        k, v = line.split(':', 1)
        m[k] = int(v.split()[0])
    return m


def cpu_times():
    f = read('/proc/stat').splitlines()[0].split()[1:]
    v = list(map(int, f))
    idle = v[3] + v[4]
    return sum(v), idle


def temp(zone):
    t = read(THERMAL.get(zone, ''), '')
    return f'{int(t) / 1000:.1f}' if t.lstrip('-').isdigit() else ''


def ina(ch, kind):
    if not INA:
        return ''
    return read(os.path.join(INA, f'{kind}{ch}_input'))


def sample(prev_cpu):
    m = meminfo()
    total, idle = cpu_times()
    cpu_pct = ''
    if prev_cpu:
        dt, di = total - prev_cpu[0], idle - prev_cpu[1]
        cpu_pct = f'{100.0 * (dt - di) / dt:.0f}' if dt > 0 else ''
    freqs = [int(read(p, '0')) // 1000 for p in CPU_FREQS]
    freqs = [f for f in freqs if f > 0]
    gpu = read(GPU_LOAD, '') if GPU_LOAD else ''
    gpu_mhz = read(GPU_FREQ, '') if GPU_FREQ else ''
    row = {
        'mem_avail_mb': m.get('MemAvailable', 0) // 1024,
        'mem_used_mb': (m.get('MemTotal', 0) - m.get('MemAvailable', 0)) // 1024,
        'swap_used_mb': (m.get('SwapTotal', 0) - m.get('SwapFree', 0)) // 1024,
        'load1': read('/proc/loadavg', '0').split()[0],
        'cpu_pct': cpu_pct,
        'cpu_mhz_min': min(freqs) if freqs else '',
        'cpu_mhz_max': max(freqs) if freqs else '',
        'gpu_pct': f'{int(gpu) / 10:.0f}' if gpu.isdigit() else '',
        'gpu_mhz': int(gpu_mhz) // 1000000 if gpu_mhz.isdigit() else '',
        'temp_cpu': temp('cpu-thermal'),
        'temp_gpu': temp('gpu-thermal'),
        'temp_tj': temp('tj-thermal'),
        'vdd_in_mv': ina(1, 'in'), 'vdd_in_ma': ina(1, 'curr'),
        'vin4_mv': ina(4, 'in'), 'vin4_ma': ina(4, 'curr'),
        'oc1': read(os.path.join(OC, 'oc1_event_cnt')) if OC else '',
        'oc2': read(os.path.join(OC, 'oc2_event_cnt')) if OC else '',
        'oc3': read(os.path.join(OC, 'oc3_event_cnt')) if OC else '',
    }
    return row, (total, idle)


def top_procs():
    try:
        out = subprocess.run(['ps', '-eo', 'rss,pid,args', '--sort=-rss', '--no-headers'],
                             capture_output=True, text=True, timeout=5).stdout.splitlines()
    except Exception as e:  # never let the monitor die over ps
        return [f'ps failed: {e}']
    lines = []
    for line in out[:6]:
        rss, pid, args = line.split(None, 2)
        lines.append(f'  {int(rss) // 1024:6d} MB  pid {pid}  {args[:160]}')
    return lines


def fsync_dir(run_dir):
    for p in glob.glob(os.path.join(run_dir, '*')):
        if os.path.isfile(p):
            try:
                fd = os.open(p, os.O_RDONLY)
                os.fsync(fd)
                os.close(fd)
            except OSError:
                pass


def uptime():
    return float(read('/proc/uptime', '0').split()[0])


def main():
    run_dir = sys.argv[1]
    stats = open(os.path.join(run_dir, 'stats.csv'), 'a', buffering=1)
    procs = open(os.path.join(run_dir, 'procs.log'), 'a', buffering=1)
    st = os.stat(run_dir)  # the container runs as root: give the files to the run directory's owner
    for p in ('stats.csv', 'procs.log', 'kernel.log', 'launch.log', 'monitor.err'):
        try:
            os.chown(os.path.join(run_dir, p), st.st_uid, st.st_gid)
        except OSError:
            pass
    stats.write(','.join(COLUMNS) + '\n')
    prev_cpu = None
    prev_up = None
    n = 0
    while True:
        up = uptime()
        row, prev_cpu = sample(prev_cpu)
        row['wall'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        row['uptime'] = f'{up:.1f}'
        row['gap_s'] = f'{up - prev_up:.1f}' if prev_up is not None else ''
        prev_up = up
        stats.write(','.join(str(row[c]) for c in COLUMNS) + '\n')
        if n % PROCS_EVERY == 0:
            procs.write(f'--- {row["wall"]} uptime {up:.1f}\n' + '\n'.join(top_procs()) + '\n')
        if n % FSYNC_EVERY == 0:
            fsync_dir(run_dir)
        n += 1
        time.sleep(max(0.0, INTERVAL - (uptime() - up)))


if __name__ == '__main__':
    main()
