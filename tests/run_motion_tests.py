"""Physical simulation of production corexy + HMI + asynchronous task scheduling."""
import ctypes
from pathlib import Path
import sys

cases = [
    'near-45-degree click follows one short diagonal with bounded path error',
    'FD ACK and model target cannot report arrival',
    'only latest pending click follows the completed task',
    'manual stop clears pending and requires recalibration',
    'current replies cannot mask missing motor B positions',
    'overcurrent protection remains active on a short move',
    'missing motor B FD ACK prevents any broadcast',
    'E2 rejection prevents any broadcast',
    'wrong direction stops without an automatic retreat',
    'one stalled motor stops both and clears queued target',
    'fresh but motionless positions cannot report completion',
    'same-position request still verifies fresh settled feedback',
    'cumulative creeping within tolerance resets the settling window',
    'missing final stop ACK prevents task completion',
    'missing preflight positions prevents motor startup',
    'model/actual mismatch at preflight revokes calibration',
    'revoking calibration in motion stops and clears queue',
    '200mA and absent B current do not invent a collision',
    'raw motion calls cannot override a tracked target',
    'single motor diagnostic verifies arrival and revokes calibration',
    'cached target-looking position cannot satisfy arrival',
    'self-test can rebuild calibration after a normal-motion fault',
    'position lifecycle survives tick counter wraparound',
    'actual HMI coordinate frame drives the mapped physical XY',
    'uncalibrated HMI frame cannot start a motor',
    'first post-zero position retains real displacement',
    'bus fault latches stop and forbids queued restart',
    'fractional Y pulse permits the next independent line task',
    'fractional X pulse permits completion of a direct line task',
]
dll = ctypes.CDLL(str(Path(__file__).with_name('boundary_harness.dll')))
dll.run_motion_case.argtypes = [ctypes.c_int]
dll.run_motion_case.restype = ctypes.c_int
failed = []
for i, name in enumerate(cases):
    ok = dll.run_motion_case(i)
    print(('PASS' if ok else 'FAIL') + ': ' + name)
    if not ok:
        failed.append((i, name))
print(f'{len(cases)-len(failed)} / {len(cases)} passed')
app_cases = [
    'Bluetooth initialization arms USART1 IRQ reception',
    'Bluetooth XY commands return immediately and report completion later',
    'S cancels current and pending targets including a queued command suffix',
    'S at final arrival clears pending target before it starts',
    'overlong command cannot execute its trailing suffix',
    'Bluetooth ring overflow stops rather than interpreting truncated commands',
    'Bluetooth UART error rearms RX and stops active motion',
    'historical CAN errors do not repeatedly revoke calibration',
    'new CAN send failure stops active and pending targets',
    'bus-off recovery stops and requires calibration',
    'same cumulative CAN error is recovered only once',
    'KEY1 cannot start a self-test over a tracked motion',
    'KEY2 toggles the magnet without calibration or XY motion and follows Bluetooth state',
    'read-only Bluetooth commands do not recover or interrupt motion',
    'overflowing or fractional/garbage distance cannot start a motor',
    'ZERO during motion stops and clears pending clicks',
    'Bluetooth does not issue an early MOVE/DONE report',
    'S received by interrupt during final ACK wait precedes pending target',
    'USART2 interrupt through App_Poll drives mapped XY and reports arrival',
    'manual stop ACK failure latches a motion fault',
    'ZERO cannot clear counters after an unconfirmed stop',
    'four separate screen presses each complete then accept the next target',
    'twelve screen presses with fractional calibrated spans include all corners',
    'PA1 starts low and exact magnet commands work without calibration or motor movement',
    'invalid magnet commands cannot energize the output',
    'Bluetooth servo targets and read-only query work without enabling XY or magnet',
    'invalid, calibration-time and unavailable servo requests cannot change the target',
    'Bluetooth K? reads both PA5 levels without switching the magnet',
    'Bluetooth servo jogs, saves limits and recalls up/down without moving XY or magnet',
    'page1 magnet follows Bluetooth state and servo buttons recall 660 and 500 us',
    'page1 ignores outward, deadzone, invalid, coalesced release and uncalibrated input',
    'held diagonal streams beyond 3 mm, leaves static motor alone and settles on release',
    'a small push and a drag beyond the old radius have the same cruising speed',
    'missing joystick frames cause a bounded stop and preserve calibration',
    'held joystick stops at soft limit and can then move inward',
    'jog continues at 600 mA and stops both motors above 600 mA',
    'jog FD ACK loss prevents the next synchronized target',
    'missing jog current feedback stops both motors',
    'jog blocks queued positioning and a normal target works after settling',
    'release before receiving preflight feedback sends no motor targets',
    'opposite joystick input changes direction within the same jog',
    'Bluetooth stop preempts a jog update and rejects continued held input',
    'full joystick reaches approximately 75 mm/s then stops within the simulated braking envelope',
    'loss of physical motion at full jog still trips the tracking guard',
]
dll.run_app_case.argtypes = [ctypes.c_int]
dll.run_app_case.restype = ctypes.c_int
for i, name in enumerate(app_cases):
    ok = dll.run_app_case(i)
    print(('PASS' if ok else 'FAIL') + ': ' + name)
    if not ok:
        failed.append(('app', i, name))
print(f'{len(cases)+len(app_cases)-len(failed)} / {len(cases)+len(app_cases)} total passed')
line_cases = [f'quadrant/slope {i}: path stays on the single connecting line' for i in range(8)]
line_cases += [
    '45 degrees +X +Y: static B requires no FD ACK',
    '45 degrees +X -Y: static A requires no FD ACK',
    '45 degrees -X +Y: static A requires no FD ACK',
    '45 degrees -X -Y: static B requires no FD ACK',
    'near-45 degrees below: tiny slow-axis move with integer RPM',
    'near-45 degrees above: tiny reverse slow-axis move with integer RPM',
    'sub-millimeter diagonal remains finite and completes',
    'short diagonal uses a shared triangular ramp',
    'FD ACK loss mid-stream forbids the next broadcast and cancels pending',
    'transverse physical displacement faults with BR=4',
    'static motor position feedback remains mandatory',
    'received S takes priority over a due trajectory update',
    'expired trajectory deadline cannot send a late target',
    'stream sends finite absolute targets with bounded endpoint',
    'post-stop 0.58 mm drift cannot complete and is corrected before DONE',
    'stop ACK requires new stable encoder samples before DONE',
    'lost encoder feedback after stop prevents DONE',
    'field log +2/-654 encoder residual completes only after fresh post-stop verification',
    'in-range streaming chatter is stopped before waiting for settled feedback',
    'continued chatter after confirmed stop still times out without DONE or new targets',
    'field 0.37 mm B axis is moving: stopped drift is corrected before DONE',
    'tiny commanded axis still rejects movement in the opposite direction',
    'truly static axis still rejects unintended displacement',
    'small positive B axis is not classified as stationary',
    'small negative B axis is not classified as stationary',
    'small positive A axis is not classified as stationary',
    'small negative A axis is not classified as stationary',
    '50 mm/s A-new B-old feedback waits for the matched pair before path checking and sending',
    '50 mm/s new packets with excessive timestamp skew wait for coherent feedback',
    'persistent incoherent feedback faults instead of silently disabling path checks',
    '50 mm/s genuine transverse path error still stops both motors',
    *[f'50 mm/s quadrant and slope {i} completes with bounded path error' for i in range(8)],
]
dll.run_line_case.argtypes=[ctypes.c_int]
dll.run_line_case.restype=ctypes.c_int
for i,name in enumerate(line_cases):
    ok=dll.run_line_case(i)
    print(('PASS' if ok else 'FAIL')+': '+name)
    if not ok: failed.append(('line',i,name))
print(f'{len(cases)+len(app_cases)+len(line_cases)-len(failed)} / {len(cases)+len(app_cases)+len(line_cases)} all motion cases passed')
marker_cases = [
    'no position packets cannot become valid actual coordinates',
    'one missing motor position cannot become valid actual coordinates',
    'signed real encoder packets convert to the measured XY',
    'freshness expires after 300ms independently for each motor',
    'actual snapshot freshness survives tick wraparound',
    'App reports moving actual position rather than commanded endpoint',
    'current replies cannot keep a stale green position valid',
    'S cancels pending motion and subsequent green reports are invalid',
    'motion fault hides green marker and clears pending motion',
    'periodic display requests coexist with arrival and stop after requests cease',
]
dll.run_marker_case.argtypes = [ctypes.c_int]
dll.run_marker_case.restype = ctypes.c_int
for i,name in enumerate(marker_cases):
    ok=dll.run_marker_case(i)
    print(('PASS' if ok else 'FAIL')+': '+name)
    if not ok: failed.append(('marker',i,name))
total=len(cases)+len(app_cases)+len(line_cases)+len(marker_cases)
print(f'{total-len(failed)} / {total} all motion/display cases passed')
sys.exit(bool(failed))
