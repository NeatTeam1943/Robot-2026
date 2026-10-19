# Simulation + AdvantageKit guide (our structure)

Our structure did not change: `Subsystems/`, `Commands/`, `RobotContainer`, `RobotMap`, `Constants/`.
Subsystems keep the same public methods; only *where they get their data from* changed.

## The idea
Every subsystem talks to hardware only through small **IO interfaces** (`IO/`):

| Interface | Real robot | Simulator | Replay (log) |
|---|---|---|---|
| `MotorIO` | `MotorIOTalonFX`, `MotorIOSparkMax` | `MotorIOTalonFXSim`, `MotorIOSparkMaxSim` | empty `MotorIO` |
| `SwitchIO` | `SwitchIODigital` | `SwitchIOSim` (reads the simulated world) | empty `SwitchIO` |
| `GyroIO` / `ModuleIO` (swerve) | `GyroIOPigeon2`, `ModuleIOTalonFX` | same hardware objects, driven by `SwerveSimulation` | empty |

Each loop a subsystem calls `io.updateInputs(inputs)` then `Logger.processInputs(...)`, so AdvantageKit logs
every input and a log can be replayed through the same subsystem code.

`RobotIO.java` is the single place that builds each subsystem with the right IO for the current mode
(`Constants/RobotMode`). `RobotContainer` just calls `RobotIO.shooter()`, `RobotIO.turret()`, ...

## Physics
AdvantageKit has no physics. We use WPILib's models through small wrappers in `Utils/Simulation/mechanisms/`
(adapted from GreenBlitz 4590, WPILib BSD license):
- `SimpleMotorSimulation` - free spinning (rollers, flywheel, swerve steering)
- `SingleJointedArmSimulation` - between hard stops (turret, intake arm, climber)
The sim IO runs the real Phoenix/REV control loops on the simulated device, steps the model with the voltage
they apply, and writes position/velocity back into the device's sim state. Constants live in `SimulationConstants`.

Still custom (WPILib has no equivalent): swerve chassis `SwervePhysics`, field `FieldObstacles`, fuel `FuelSimulation`.
`SwerveSimulation` is stepped by `Swerve.simulationPeriodic()`; `SimulationManager` handles battery sag and 3D poses.

## Add a mechanism (checklist)
1. Reuse `MotorIO`/`SwitchIO` (or create `FooIO` with `@AutoLog` inputs and default no-op methods).
2. Real implementation wraps the hardware; sim implementation extends it and steps a mechanism model.
3. The subsystem takes the IO in its constructor and calls `updateInputs` + `Logger.processInputs` in `periodic()`.
4. Add a factory method in `RobotIO` with the REAL / SIM / REPLAY choice.
5. Add its pose/current to `SimulationManager` if it should show in the 3D view.

## Logging
- Inputs: `@AutoLog` (annotation processor line in `build.gradle`, version read from `vendordeps/AdvantageKit.json`).
- Outputs: `Logger.recordOutput("Key", value)`. View in AdvantageScope; sim logs go to `logs/`.

## Gotchas
- Getters return values from the last `periodic()`. Tests must call `periodic()` after changing a fake input
  (see `test/.../TestIO.java`).
- Build with the WPILib JDK (`C:\Users\Public\wpilib\2026\jdk`); the system Java 25 breaks Gradle.
- Not modelled any more: motor current limits, hold voltage and brake/coast on mechanisms.
