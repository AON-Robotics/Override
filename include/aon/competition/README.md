# Competition

Code related to the driver controlled portion of the match and the autonomous routines should go here.

 - [Operator Control](./operator-control.hpp)
 - [Autonomous Routines](./autonomous-routines.hpp)

## Resetting OTOS at a known reference

Use this sequence inside a competition autonomous routine or the debug Auton Runner when the first 12-inch move ends at the intended origin. The default move settles at the target. A stale pose, stall, or timeout stops the drive and returns failure.

```cpp
if (!drivetrain.driveProfiled(12)) return -1;
const auto reset = otos.reset();
if (reset.outcome != aon::coprocessor::CommandOutcome::PoseAdopted) return -1;
return drivetrain.driveProfiled(12) ? 0 : -1;
```

`otos.reset()` brakes the drive and holds its output while the Brain sends `RESET_TRACKING` to the Pi. A brake failure returns `BrakeFailed` before dispatch. The reset has a 500 ms command deadline. Success requires a matching ACK and a fresh raw OTOS sample within 0.25 inches and 2 degrees of zero. The Brain adopts exactly `(0, 0, 0)` as its origin.
