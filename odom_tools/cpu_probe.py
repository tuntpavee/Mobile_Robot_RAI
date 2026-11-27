#!/usr/bin/env python3
"""No motion. Sample CPU per process over N seconds (from /proc), plus load, temp, throttling.
Usage: cpu_probe.py <seconds> <label>"""
import os, subprocess, sys, time
HZ = os.sysconf('SC_CLK_TCK'); NCPU = os.cpu_count()

def total():
    return sum(map(int, open('/proc/stat').readline().split()[1:]))

def procs():
    out = {}
    for p in os.listdir('/proc'):
        if not p.isdigit():
            continue
        try:
            st = open(f'/proc/{p}/stat').read()
            f = st[st.rfind(')') + 2:].split()
            args = open(f'/proc/{p}/cmdline').read().replace('\0', ' ').strip()
            out[int(p)] = (int(f[11]) + int(f[12]), args)
        except OSError:
            pass
    return out

def name(args):
    for key in ['--ros-args -r __node:=', '__node:=']:
        if key in args:
            return args.split(key)[1].split()[0]
    a = args.split()
    if not a:
        return '?'
    exe = os.path.basename(a[0])
    if exe.startswith('python') and len(a) > 1:
        return os.path.basename(a[1])
    return exe

dur, label = float(sys.argv[1]), sys.argv[2]
t0, p0 = total(), procs()
temps = []
end = time.time() + dur
while time.time() < end:
    temps.append(float(subprocess.run(['vcgencmd', 'measure_temp'], capture_output=True, text=True).stdout.split('=')[1].split("'")[0]))
    time.sleep(2)
t1, p1 = total(), procs()
idle = None
busy = []
for pid, (ticks, args) in p1.items():
    if pid in p0:
        d = ticks - p0[pid][0]
        if d > 0:
            busy.append((100.0 * d / HZ / dur, name(args)))
busy.sort(reverse=True)
s = sum(b for b, _ in busy)
load = open('/proc/loadavg').read().split()[:3]
thr = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True).stdout.strip()
freq = int(open('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq').read()) // 1000
mem = [l for l in open('/proc/meminfo') if l.startswith(('MemTotal', 'MemAvailable'))]
mt, ma = [int(l.split()[1]) // 1024 for l in mem]
print(f'== {label}: {dur:.0f} s, {NCPU} cores')
print(f'total CPU {s:.0f}% of {NCPU * 100}% ({s / NCPU:.0f}% of the whole Pi), load {" ".join(load)}, '
      f'temp max {max(temps):.1f} C, {freq} MHz, {thr}, RAM used {mt - ma}/{mt} MB')
for b, n in busy[:14]:
    print(f'  {b:6.1f}%  {n}')
