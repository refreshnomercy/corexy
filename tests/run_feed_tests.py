import ctypes
from pathlib import Path
import sys
dll=ctypes.CDLL(str((Path(__file__).parent/'boundary_harness.dll').resolve()))
dll.run_feed_case.argtypes=[ctypes.c_int]
names=[
 'idle web speed change is acknowledged and used by G moves',
 'invalid ranges and malformed speed commands do not change feed',
 '5 and 50 mm/s limits are accepted',
 'speed changes during a move are rejected without changing the active task',
 'calibration cannot change speed halfway through homing',
 'capability and telemetry report actual selected web feed',
 'boot restores default web feed of 20 mm/s',
 'web feed cannot change screen/BT jog or homing speed',
]
failed=0
for i,name in enumerate(names):
 ok=bool(dll.run_feed_case(i)); failed+=not ok
 print(('PASS' if ok else 'FAIL')+': '+name)
print(f'{len(names)-failed}/{len(names)} feed cases passed')
sys.exit(bool(failed))
