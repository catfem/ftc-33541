# Team 33541 driver controls

Both OpModes use gamepad 1. **A latches a motor stop.** Releasing A leaves every motor
off. Release the sticks, triggers and buttons, then press the right bumper (RB) once.
The shooter needs a new B press. The flywheel coasts after power is removed and the
servos hold their last commanded positions. The gamepad stop requires a running
OpMode and a working controller connection.

## 33541: Shooter Bot

| Input | Action |
| --- | --- |
| Left stick | Forward, backward and strafe |
| Right stick X | Turn |
| B | Toggle the shooter at a positive RPM target |
| D-pad up / down | Adjust the target by 250 RPM between 0 and 6000. Zero turns the shooter off. |
| Hold RT | Run intake and supply while READY. Holding RT resumes feeding after speed recovers. |
| Hold LT | Reverse intake and supply even with the shooter off. Both triggers together stop feeding. |
| Y | Toggle the blocker between 0 and 0.5 |
| X | Toggle the flowers between 0 and 0.7 with the second servo mirrored |

READY requires a positive target and measured speed within 5% of it for 200 ms.
Changing the target, switching the shooter off, a gap over 100 ms between speed samples,
or leaving the speed band resets that timer. The initial target is 3000 RPM.

The active robot configuration must include motors `LF`, `LB`, `RF`, `RB`, `shooter`,
`intake`, `supply` and servos `ballin`, `flower1`, `flower2`. The shooter requires an encoder.

## 33541: Hardware Check

Use this after wiring or gearing changes. It requires the four drive motors and `shooter`.
Support the chassis with the wheels clear, remove game pieces and keep the wheel area clear.

1. Start with the left bumper (LB) released. Hold LB and exactly one selector.
   D-pad left selects LF, D-pad right selects RF, X selects LB (left back), and B selects RB (right back).
   The selected wheel receives 15% forward power. Release LB to stop. Verify each wheel separately.
2. The diagnostic never commands shooter power. With LB released, Y zeros the displayed
   tick delta. Compare encoder counts against independently observed flywheel turns.
   At 1:1, ten turns correspond to 280 ticks in magnitude.
3. If the ratio changes, update the output ticks per revolution, rated output RPM and
   flywheel revolutions per output revolution in `subsystems/ShooterControl.java`.
   Verify the measured RPM against an independent tachometer before relying on READY.

## Local tests

From the repository root, run `./gradlew :TeamCode:testDebugUnitTest` on macOS or Linux
or `gradlew.bat :TeamCode:testDebugUnitTest` on Windows. Use `:TeamCode:assembleDebug`
to build the Robot Controller app. The tests cover the gamepad and shooter logic.
Wheel identity, encoder calibration and loaded recovery time require the robot.
