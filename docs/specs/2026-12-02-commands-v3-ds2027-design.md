# Commands v3 and the 2027 Driver Station: design

Date: 2026-12-02. Branch: `nick-test` (from 6dad3e9). WPILib 2027.0.0-alpha-7.

## Goal

Move the robot program from Commands v2 to Commands v3 and use the 2027 Driver Station (DS)
features. The robot must behave the same as before in each mode. The change is in how the code
is built, how modes are picked, and what the drivers see and feel.

## User decisions (2026-12-02)

- Autos, calibration procedures, pit actions and tuning actions are all DS opmodes. The Elastic
  auto chooser, the calibration picker and the dashboard command buttons go away.
- DS display status lines, a gamepad chooser before the match, gamepad rumble and LEDs, and two
  teleop opmodes ("Match" and "Practice").
- The robot-code sims are not run (unit tests only).

## Facts found (checked)

- The Commands v3 vendordep declares a conflict with Commands v2: both cannot be in one program.
- `yams_commands2.json` needs Commands v2. YAMS and ChoreoLib are not imported anywhere: remove both.
- BLine only has a v2 command (`FollowPathV2`). `bline.following.FollowerSession` has no command
  dependency (initialize / execute / isFinished / end, events through an `EventRun`).
- `SysIdRoutine` is Commands v2 only. `org.wpilib.sysid.SysIdRoutineLog` is in wpilibj.
- v3 coroutines need `--add-opens java.base/jdk.internal.vm=ALL-UNNAMED`. GradleRIO adds it for the
  robot deploy, sim and tests (strings in `WPILibJavaArtifact` and `WPIJavaExtension`). A minimal
  v3 JUnit test passed under Gradle; plain `java` without the flag fails.
- The v3 scheduler never cancels commands on disable, and has no `ignoringDisable`.
- v3 `Scheduler.run()` order: stale bindings, periodic sideloads, triggers, default commands,
  commands. A command that schedules another makes it a child; a child ends with its parent.
- A v3 trigger made while an opmode is selected (and no command runs) is scoped to that opmode and
  is removed when another opmode is picked.
- Opmodes are built when they are picked on the DS (disabled). The constructor may take the robot
  class. `start()` at enable, `periodic()` while enabled, `end()` at disable, then `close()`.
- `DriverStationDisplay` keeps lines for one loop: add them each loop, then `updateLines()`.
- `DSGamepadChooser.update()` reads the D-pad "pressed" edges: D-pad up/down picks a line,
  left/right changes its value. It must not run while the D-pad drives the robot.

## Design

### Robot framework

`Robot` extends `OpModeRobot` (was `TimedRobot`). Each loop (`robotPeriodic`):

1. Hoot replay, PDH, health (as before).
2. `Periodics.run()`: every mechanism's and helper's `periodic()`, in the order they were made (the
   v2 order: subsystems before commands).
3. `Robot.alwaysLoop().poll()`: a WPILib `EventLoop` for buttons that must work while disabled.
4. `Scheduler.getDefault().run()` only while enabled. `disabledInit()` calls `cancelAll()`.
   This gives the v2 rule: no command runs while disabled, and default commands start at enable.
5. Telemetry, poses, alerts, then the DS display (`DsStatus`) and `DriverStationDisplay.updateLines()`.

`RobotContainer` builds the mechanisms once at boot, as before. It no longer binds the driver
controls: the teleop opmodes do.

### Mechanisms

Each `SubsystemBase` becomes a class that implements `org.wpilib.command3.Mechanism` and registers
its `periodic()` with `Periodics` in its constructor. Command factories keep their names and
behavior, written with the v3 builders:

| v2 | v3 |
| --- | --- |
| `run(r)` | `run(co -> { while (true) { r.run(); co.yield(); } })` via helper `Cmds.loop(mech, name, r)` |
| `runOnce(r)` | `Cmds.once(name, r, mechs...)` |
| `beforeStarting` / `finallyDo` | code before the loop / `whenCanceled` + code after the loop |
| `Commands.parallel / sequence / race` | `Command.parallel / sequence / race(...).named(..)` |
| `waitSeconds`, `waitUntil`, `withTimeout` | `Command.waitFor`, `Command.waitUntil`, `withTimeout` |
| `defer(supplier)` | `Command.noRequirements(co -> co.await(supplier.get()))` |
| `either(a, b, cond)` | a coroutine: `co.await(cond ? a : b)` |
| `asProxy()` | not needed: a root without requirements awaits children, which own their mechanisms only while they run |
| `ignoringDisable(true)` | a plain `Runnable` on the always loop |

`Superstructure` is not a mechanism (it requires nothing); it keeps its `periodic()` in `Periodics`.

### Opmodes (DS list)

Registered in `Robot` with `addOpMode(mode, name, group, description, factory)` and
`publishOpModes()`.

- **Teleop** (group "Drive"):
  - "Match": the bindings of today's `RobotContainer.configureDriver()`.
  - "Practice": the same bindings, drive and turn speed at 50 % (`DriveCommands.teleop` gets a
    speed scale).
- **Autonomous** (group "Auto"): "Do nothing", "Right trench + bump x2", "Left trench + bump x2",
  "Right trench x2, shoot on the move", "Left trench x2, shoot on the move". `start()` schedules the
  routine. The routine is a root command without requirements. Path events (`intake`, `prepare`,
  `shoot`) are forked by the root, so they end with the auto (this replaces `cancelEvents()`).
- **Utility** (group "Calibration"): one opmode per procedure (Shot table, Steer zero, Turret zero,
  Intake zero, Hood zero, Feeder tuning, Drive SysId). The test gamepad (port 2) works as before.
  The turret hold starts at enable for procedures that do not aim. Capture and Save: test pad (as
  before) and the Elastic buttons, which become `TunableBoolean` buttons on the always loop.
- **Utility** (group "Pit"): "Swerve self-test", "Wheels forward", "Zero turret (in jig)",
  "Reset heading". Each runs its action at enable.
- **Utility** (group "Tuning"): "Wheel radius".

The opmode list is fixed at boot. Every opmode is a small class built by a factory that gets the
`RobotContainer`.

### Path following

`autos/FollowPath` (new): a v3 command that requires the drive and runs a BLine `FollowerSession`
(same gains, telemetry, flip and trench brake). Its `EventRun` puts event names in an `AutoEvents`
queue. The auto root command forks the command for each queued name every loop.

### SysId

`Drive.sysId(...)` is rebuilt on `SysIdRoutineLog`: quasistatic ramp (1 V/s, as v2's default) and
dynamic step (7 V, as before), 10 s timeout, the same three routines and logged signals.

### DS 2027 features

- **DS display** (`ds/DsStatus`): lines each loop. Always: opmode, field pose ("seeded" / "NO FIELD
  POSE"), shot ("ready" / "blocked by ..."), intake (out / in / packing), the count of active
  alerts and the text of the most severe one. In a calibration opmode: step, instructions, the four
  readings and the last message.
- **Gamepad chooser** (`ds/MatchOptions`, driver pad, port 0): updated only while disabled. Lines:
  "Auto delay s" (0 to 5, step 0.5, default 0), "Auto shoot time s" (1 to 5, step 0.5, default 2.5;
  replaces the Elastic "Auto/Shoot Time s"), "Shoot on the move" (On/Off, default On; replaces the
  Elastic "Shooter/Shoot On The Move"). The auto waits the delay before its first move. Values are
  logged under "Match Options/".
- **Rumble and LEDs** (`ds/DriverFeedback`, driver pad): a short rumble when the first field pose
  is found; a short rumble when the shot becomes ready while the right trigger is held; a strong
  0.5 s rumble at the rising edge of the trench alert. Gamepad LED: red = no field pose, yellow =
  pose but shot not ready, green = shot ready. Off while disabled. Only on pads that report the
  output.

### Other ports

- `HealthMonitor` logs command start / end / cancel from `Scheduler.addEventListener`.
- `LightSubsystem` (not built anywhere): ported only so it compiles.
- The sim tests (`SimSmokeTest`, `SimSotmTest`, `SimCalibrationTest`): ported so they compile and
  pick opmodes through `DriverStationSim.setOpMode`. Not run (user, 2026-10-23).
- The Elastic layout (`deploy/elastic-layout.json`): remove the widgets for the removed topics
  (Auto Selection, Calibration/Procedure, command buttons).

## Error handling

- A failed `schedule()` result in an opmode is logged and shown on the DS display.
- An auto that finishes early leaves the robot stopped; the opmode does nothing after.
- An exception inside a command ends that command and is printed by the scheduler (v3 behavior).

## Testing

- `./gradlew build` (unit tests). New unit tests:
  - `Cmds` helpers: once / loop / cancel cleanup run in an independent scheduler.
  - `AutoEvents`: a queued event is forked by the root and ends with the root.
  - `MatchOptions` value ranges and defaults.
  - `DriverFeedback` rumble edges (a fake clock).
- Not run: sims. Not checked: the robot (it is a code change only; deploy is the user's call).

## Out of scope

- No behavior change in drive, intake, shooter or vision logic.
- No new autos.
