# Host controller regression tests

Run from the repository root:

```sh
python3 tests/host/run_tests.py
CC=clang python3 tests/host/run_tests.py --header-only
```

Only Python's standard library and a C11 compiler with AddressSanitizer and
UndefinedBehaviorSanitizer are required. `CC` accepts a compiler command and
optional arguments. Each suite is compiled with strict warnings as errors,
ASan, and UBSan. Executables are created in an automatically cleaned temporary
directory, never in the repository. Apple clang does not support LeakSanitizer;
its address sanitizer remains enabled with leak detection disabled on macOS.

- `test_motion.c` includes the actual production `chassis_motion.h`. It covers
  vector acceleration at axial/diagonal/oblique angles, deceleration, exact zero
  before reversal, no target overshoot, invalid vector-ramp dt, signed current
  slewing/cross-zero/large changes, and bounded proportional residual braking.
- `test_chassis.c` links the actual production `Application/Src/chassis.c` and
  `Framework/Src/algorithm/pid.c`, using the actual `chassis.h` and `pid.h`.
  Only hardware-facing dependencies are replaced by `stubs/`. Dummy feedback
  deliberately stays at zero while starting, so current/feedforward discontinuity
  cannot be hidden by an ideal plant. The tests check outgoing motor currents,
  not only telemetry. Brake feedback steps test both signs and the 2.5 A ceiling.
  Safety paths check immediate zero and cleared controller history, plus a
  limited first tick when mocked valid feedback is restored. This does not
  verify or imply automatic recovery of real hardware: the DJI driver's actual
  offline fault latch and reset/re-enable lifecycle are not linked or covered
  by these mocks. Signed integral tests cover freeze when
  deepening final amplitude/slew saturation and allow unwinding despite slew
  saturation. Target tests cover no overshoot, zero-first reversal, wheel-speed
  limits, and brake-state clearing on stop/restart.

Residual braking treats direction and proportional brake magnitude as hard
safety bounds: stale positive-power current is withdrawn immediately before
ramping reverse current from zero; old opposite current above the current brake
request is immediately reduced. Those withdrawals and stationary/disabled zero
are intentional exceptions to the 20 A/s increase limit. Tests include both
signs of drive-to-brake, residual feedback reversal, old 6 A to 2.5 A, and
low-speed taper from 2.5 A to 0.2 A at 50 deg/s. Normal drive requests opposing
measured motion use the same safe-history projection, including brake-to-drive
transitions. Finite extreme-target and arithmetic-overflow regressions cover
`1e20` vector targets, `FLT_MAX` angular input/dt, and `FLT_MIN` feedforward dt;
every mocked motor write asserts finiteness.

The host test translation unit locally renames the embedded PID typedef spelling
while including the real header, avoiding its `pid_t` name collision with POSIX
stdlib on macOS. Production sources and header layout are not changed.

This is a controller regression harness, not a traction/slip estimator or a
physical motor, CAN, RTOS, timing, thermal, or power-system validation.
