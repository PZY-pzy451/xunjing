#!/usr/bin/env python3
"""task-16: make mono_euroc example offline-fast by default (skip realtime usleep
unless ORB_REALTIME env is set). Example-only pacing change; algorithm untouched."""
from pathlib import Path

p = Path("/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/mono_euroc.cc")
s = p.read_text(encoding="utf-8")
old = '''            if(ttrack<T) {
                //std::cout << "usleep: " << (dT-ttrack) << std::endl;
                usleep((T-ttrack)*1e6); // 1e6
            }
'''
new = '''            // task-16 offline fast mode: skip real-time pacing unless ORB_REALTIME is set.
            if(ttrack<T && std::getenv("ORB_REALTIME") != nullptr) {
                usleep((T-ttrack)*1e6); // 1e6
            }
'''
if old in s:
    p.write_text(s.replace(old, new, 1), encoding="utf-8")
    print("patched mono_euroc.cc fast mode")
elif new in s:
    print("mono_euroc.cc already patched")
else:
    raise SystemExit("pattern not found in mono_euroc.cc")
