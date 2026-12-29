#!/bin/bash
# Inspect VINS/ORB build processes + memory/swap pressure.
echo "=== memory / swap ==="; free -h | head -3
echo "=== load ==="; cat /proc/loadavg
echo "=== top ==="; top -b -n1 | head -12
echo "=== cc1plus / make / ld / python ==="
ps -eo pid,ppid,stat,pcpu,rss,etime,args --sort=-rss | grep -E 'cc1plus|make -j|ld |make_euroc_bag|catkin_make|vins_node|stereo_inertial' | grep -v grep | cut -c1-150
echo "=== cc1plus source files ==="
for p in $(pgrep -x cc1plus 2>/dev/null || pgrep cc1plus); do
  f=$(tr '\0' ' ' < /proc/$p/cmdline | grep -oE '[^ ]+\.cpp' | tail -1)
  echo "PID=$p $f"
done
