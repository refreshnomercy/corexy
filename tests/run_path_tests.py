import ctypes
from pathlib import Path
import sys
dll=ctypes.CDLL(str(Path(__file__).with_name('boundary_harness.dll').resolve()))
dll.run_path_case.argtypes=[ctypes.c_int]
dll.get_host_console.restype=ctypes.c_char_p
names=['60 collinear points run continuously with one final stop',
 'gentle corners retain nonzero junction speed','sharp corners decelerate within path guard',
 'reversal is legal and controlled','closed stroke returns to start','tiny stroke completes',
 'upload cannot start motion','out-of-order point rejected','soft limit before execution',
 'incomplete upload rejected','checksum mismatch rejected','capacity limit checked',
 'stop discards uploaded data','abandoned upload expires','FD ACK loss forbids next sync',
 'encoder loss aborts','S preempts trajectory','transverse displacement aborts',
 'overcurrent remains active','physical stall aborts','other XY cannot replace stroke',
 'pen must be down before execution','DONE requires post-stop fresh stable encoders',
 'S inside FD ACK wait prevents synchronized restart',
 'pen lift overlaps encoder validation and still waits 80ms',
 'repeated automatic lift profile completes','missing stop ACK cannot trigger pen change',
 'lost post-stop feedback cannot report DONE during lift',
 'post-stop drift after lift aborts without drawing an unverified correction',
 'rapid travel lands only after acknowledged XY stop',
 'late trajectory update cannot jump over a corner',
 'writing settings enforce ranges and integers','serial stroke upload echoes end action and checksum',
 'already-at-target travel remains valid','128 short segments preserve continuous execution',
 '120 mm/s high-acceleration curved closed stroke','settings cannot change a buffered stroke',
 'manual pen movement cannot interrupt an active stroke',
 'closed stroke with no physical travel cannot report DONE',
 'sub-frame closed retrace actually moves before returning to start',
 '450mA writing load no longer uses the slow-map 300mA threshold',
 '1500mA writing boundary is allowed; threshold is strictly greater than',
 '1501mA motor B still trips current protection',
 'telemetry reports actual writing limit without truncating saved spans',
 'stalled mechanics at 450mA still fail encoder/path protection']
failed=[]
for i,name in enumerate(names):
 ok=dll.run_path_case(i)
 print(('PASS' if ok else 'FAIL')+': '+name)
 if not ok:
  failed.append(i)
  print(dll.get_host_console().decode('utf-8',errors='replace')[-2400:])
print(f'{len(names)-len(failed)}/{len(names)} passed')
dll.get_path_peak_error.restype=ctypes.c_float
for name,fn in [('cold start',dll.simulate_jiang),('at first entry',dll.simulate_jiang_from_entry)]:
 elapsed=fn();peak=dll.get_path_peak_error()
 print(f'Jiang 13.73mm, 9 strokes, {name}: {elapsed}ms; peak path error {peak:.3f}mm (motor simulation)')
 if not 0<elapsed<5500 or peak>0.5:failed.append(name)
sys.exit(bool(failed))
