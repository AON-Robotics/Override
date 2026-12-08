# Competition

Code related to the driver controlled portion of the match and the autonomous routines should go here.

 - [Operator Control](./operator-control.hpp)
 - [Autonomous Routines](./autonomous-routines.hpp)

## Resetting OTOS at a known reference

This competition autonomous example starts at `(0, 0, 0)` and uses the point 12 inches ahead as the new origin. The routine checks that it reached the reference after the first move returns.

```cpp
int resetAtReference() {
  const aon::Pose reference{12, 0, 0};
  drivetrain.move(12);
  if (!drivetrain.hasFreshPose() || drivetrain.getPose().distanceTo(reference) > 0.5) {
    return -1;
  }

  if (otos.reset().outcome != aon::coprocessor::CommandOutcome::PoseAdopted) {
    return -1;
  }

  drivetrain.move(12);
  return 0;
}
```

`otos.reset()` sends `RESET_TRACKING` to the Pi once, with a 500 ms deadline. It returns `PoseAdopted` after a matching ACK and a fresh OTOS sample within 0.25 inches and 2 degrees of zero. The Brain adopts `(0, 0, 0)` as its origin. The routine chooses when to call it.
