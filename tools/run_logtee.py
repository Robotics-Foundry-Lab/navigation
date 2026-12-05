#!/usr/bin/env python3
"""Copy stdin to stdout unchanged (docker logs keep working) and to a file with uptime + wall clock prefix.

Usage: ... | run_logtee.py <file>
The uptime prefix keeps lines comparable with stats.csv and kernel.log when the wall clock is wrong
(the Jetson has no working RTC offline). run_monitor.py fsyncs the file every few seconds.
"""
import os
import sys
import time


def uptime():
    with open('/proc/uptime') as f:
        return float(f.read().split()[0])


def main():
    out = sys.stdout.buffer
    with open(sys.argv[1], 'ab', buffering=0) as log:
        try:  # the container runs as root: give the file to the run directory's owner
            st = os.stat(os.path.dirname(os.path.abspath(sys.argv[1])))
            os.chown(sys.argv[1], st.st_uid, st.st_gid)
        except OSError:
            pass
        for line in sys.stdin.buffer:
            try:
                out.write(line)
                out.flush()
            except OSError:
                pass  # keep logging to the file even if docker's stdout goes away
            prefix = f'{time.strftime("%Y-%m-%dT%H:%M:%S")} up={uptime():.2f} '.encode()
            log.write(prefix + line)


if __name__ == '__main__':
    main()
