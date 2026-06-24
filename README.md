# Team 1943 — Robot 2026

Java robot code for [FIRST Robotics Competition](https://www.firstinspires.org/robotics/frc) **2026** (game: **REBUILT**). Built on WPILib’s command-based framework with a swerve drivetrain, vision-assisted aiming, and a full ball-handling pipeline from intake through shooter.

## Robot overview

| Subsystem | Description |
|-----------|-------------|
| **Swerve drive** | Four CTRE Talon FX modules with CANcoders and a Pigeon 2 gyro. Field-relative teleop drive with pose estimation. |
| **Turret** | Rotates to track the hub based on robot pose; can be zeroed on demand. |
| **Shooter** | Dual-motor flywheel with velocity PID. Target speed is computed from distance to the hub using an on-field lookup table. |
| **Intake** | Floor intake roller plus a deployable intake axis (extend/fold). |
| **Transport** | Storage and neck conveyors move game pieces toward the shooter. |
| **Climber** | Position-controlled climb mechanism with preset open/closed positions. |
| **Vision** | Limelight integration for pose updates and alignment (`LimelightSwerve`). |
| **Autonomous** | [PathPlanner](https://pathplanner.dev/) autos deployed from `src/main/deploy/pathplanner/`. |

## Tech stack

- **Language:** Java 17
- **Framework:** WPILib 2026 (GradleRIO `2026.2.1`)
- **Architecture:** Command-based (`SubsystemBase` + `Command`)
- **Vendor libraries:** CTRE Phoenix 6, REVLib, PathPlannerLib

## Project structure

```
src/main/java/frc/robot/
├── Commands/          # One-off and composable commands (drive, shoot, intake, transport, climb)
├── Constants/         # Tuning values, field geometry, PID gains
├── Subsystems/        # Hardware interfaces (Swerve, Shooter, Turret, Intake, etc.)
├── Utils/             # Helpers (field math, shooter lookup, Limelight, swerve utilities)
├── Robot.java         # Robot lifecycle (init, periodic, mode transitions)
├── RobotContainer.java # Subsystem creation, default commands, bindings, auto chooser
└── RobotMap.java      # CAN IDs, DIO ports, gear ratios, controller ports

src/main/deploy/       # Files copied to the roboRIO on deploy (PathPlanner paths/autos)
src/test/java/         # Unit tests (JUnit 5 + Mockito)
frc/lib/               # Shared swerve / conversion utilities
vendordeps/            # Third-party library manifests
```

### Key files to know

| File | Purpose |
|------|---------|
| `RobotMap.java` | Motor IDs, sensor ports, swerve module offsets |
| `FieldConstants.java` | Hub, depot, tower, and other field landmarks (alliance-relative) |
| `ShooterConstants.java` | Flywheel PID and distance→RPS lookup table |
| `SwerveConstants.java` | Drive kinematics, module layout, controller scaling |
| `RobotContainer.java` | Teleop bindings, default commands, auto selection |

## Prerequisites

1. [WPILib 2026](https://docs.wpilib.org/) installed (includes VS Code with the WPILib extension, JDK 17, and Gradle).
2. Network access to the robot radio or roboRIO when deploying.
3. Team number **1943** is set in `.wpilib/wpilib_preferences.json`.

## Build, test, and deploy

From the project root, or using the WPILib VS Code command palette:

| Task | Gradle command |
|------|----------------|
| Build | `./gradlew build` |
| Run unit tests | `./gradlew test` |
| Deploy to roboRIO | `./gradlew deploy` |
| Simulate | *Simulate Robot* in VS Code (WPILib) |

On Windows, use `gradlew.bat` instead of `./gradlew`.

Deployed static files (PathPlanner autos, paths, settings) are copied from `src/main/deploy/` to `/home/lvuser/deploy` on the roboRIO.

## Simulation

Desktop simulation is disabled in `build.gradle` (`includeDesktopSupport = false`). Use the WPILib simulator through VS Code for GUI and driver-station testing when needed.

## Teleop controls

Two Xbox controllers are used:

- **Port 0 — Driver:** swerve drive, gyro zero, combined shoot sequence
- **Port 1 — Operator:** mechanisms (intake, transport, shooter tuning, climb, turret)

Bindings are defined in `RobotContainer.configureButtonBindings()`. Summary of primary controls:

### Driver (port 0)

| Control | Action |
|---------|--------|
| Left stick | Translation (field-relative when left bumper held) |
| Right stick X | Rotation |
| **A** | Zero gyro heading |
| **B** (hold) | Feed storage + neck to shooter while spinning flywheel to hub distance |

### Operator (port 1)

| Control | Action |
|---------|--------|
| **Left bumper** (hold) | Spin shooter to distance-based hub velocity |
| **Right bumper** (hold) | Manual shooter velocity (left stick Y) |
| **Right trigger** (hold) | Direct shooter duty cycle (right stick Y) |
| **Right bumper** (alt.) | Intake + storage transport |
| **Left bumper** (alt.) | Intake only |
| **X** (hold) | Storage + neck feed toward shooter |
| **Y** (hold) | Run storage transport |
| **B** (hold) | Transport to neck end / fold intake (see bindings in code) |
| **Right trigger** (alt.) | Storage transport |
| **Left trigger** (hold) | Climb to open position |
| **POV Up / Down** | Climb to open / closed preset |
| **POV Left / Right** | Fold / extend intake axis (manual or preset) |
| **Start** (hold) | Zero turret |

> **Note:** Some buttons have multiple bindings in `RobotContainer` from iterative development. Check `configureButtonBindings()` for the active mapping before competition.

## Autonomous

Autos are registered in `RobotContainer.configureAutoChooser()` and selected on the SmartDashboard / Shuffleboard chooser (`DashboardConstants.kAutoChooserKey`).

PathPlanner files live under:

```
src/main/deploy/pathplanner/
├── autos/
├── paths/
└── settings.json
```

`AutoBuilderWrapper` wires PathPlanner’s `AutoBuilder` to the swerve subsystem for trajectory following.

## Tuning

### Shooter distance lookup

`ShooterUtils.calculateTargetRPS()` interpolates between characterized distance/RPS pairs in `ShooterConstants.RpsClass`. After on-field testing, update:

- `kLookupDistancesMeters`
- `kLookupRps`

### Swerve modules

Per-module CANcoder angle offsets and motor IDs are in `RobotMap.SwerveMap`. Re-calibrate offsets after mechanical changes.

### Field geometry

`FieldConstants` stores hub and field feature positions used for turret aiming and shot distance. Values follow the blue-alliance convention and are mirrored for red via `getAllianceRelative()`.

### Dashboard

Tunable values and telemetry keys are centralized in `DashboardConstants` for use with Shuffleboard or Elastic.

## Tests

Unit tests cover subsystem logic without hardware:

```bash
./gradlew test
```

Test classes: `ShooterTest`, `TurretTest`, `IntakeAxisTests`, `NeckTransportTests`.

## SysId

A `SysidSwerve` subsystem variant exists for characterization. Swap it in `RobotContainer` (and comment out the standard `Swerve` instance) when running drive system identification — only one instance can own the same motor ports.

## License

WPILib and vendor library code are subject to their respective licenses (see WPILib BSD license in the WPILib distribution). Team-specific code is maintained by Team 1943.
