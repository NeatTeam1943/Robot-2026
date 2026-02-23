// package frc.robot.Subsystems.Swerve;

// import edu.wpi.first.units.measure.MutDistance;
// import edu.wpi.first.units.measure.MutLinearVelocity;
// import edu.wpi.first.units.measure.MutVoltage;
// import edu.wpi.first.units.measure.Time;
// import edu.wpi.first.units.measure.Velocity;
// import edu.wpi.first.units.measure.Voltage;
// import edu.wpi.first.wpilibj.RobotController;
// import edu.wpi.first.wpilibj2.command.Command;
// import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
// import frc.robot.RobotMap;
// import frc.robot.Constants.SwerveConstants;
// import frc.robot.RobotMap.SwerveMap;

// import static edu.wpi.first.units.Units.Meters;
// import static edu.wpi.first.units.Units.MetersPerSecond;
// import static edu.wpi.first.units.Units.Second;
// import static edu.wpi.first.units.Units.Seconds;
// import static edu.wpi.first.units.Units.Volts;

// public class SysidSwerve extends Swerve {
//     // Mutable holder for unit-safe voltage values, persisted to avoid reallocation.
//     private final MutVoltage m_appliedVoltage = Volts.mutable(SwerveConstants.SysidConstants.kVoltsMutableMagnitude);
//     // Mutable holder for unit-safe linear distance values, persisted to avoid
//     // reallocation.
//     private final MutDistance m_distance = Meters.mutable(SwerveConstants.SysidConstants.kMetersMutableInitialMagnitude);
//     // Mutable holder for unit-safe linear velocity values, persisted to avoid
//     // reallocation.
//     private final MutLinearVelocity m_velocity = MetersPerSecond.mutable(SwerveConstants.SysidConstants.kMetersPerSecondMutableValue);

//     private final Velocity<edu.wpi.first.units.VoltageUnit> rampRate = Volts.per(Seconds).of(SwerveConstants.SysidConstants.kVoltsPerSecondOfMagnitude);
//     private final Voltage stepVoltage = Volts.of(SwerveConstants.SysidConstants.kVoltsOfMagnitude);
//     private final Time timeout = Second.of(SwerveConstants.SysidConstants.kSecondOfMagnitude);

//     public SysIdRoutine getDriveSysIdRoutine() {
//         SwerveModule mod1 = mSwerveMods[RobotMap.SwerveMap.FrontLeftModule.kModuleNumber];
//         SwerveModule mod2 = mSwerveMods[RobotMap.SwerveMap.FrontRightModule.kModuleNumber];
//         SwerveModule mod3 = mSwerveMods[RobotMap.SwerveMap.BackLeftModule.kModuleNumber];
//         SwerveModule mod4 = mSwerveMods[RobotMap.SwerveMap.BackRightModule.kModuleNumber];
//         SysIdRoutine driveRoutine = new SysIdRoutine(new SysIdRoutine.Config(rampRate, stepVoltage, timeout),
//                 new SysIdRoutine.Mechanism((voltage) -> {
//                     mod1.getDriveMotor().setVoltage(voltage.in(Volts));
//                     mod2.getDriveMotor().setVoltage(voltage.in(Volts));
//                     mod3.getDriveMotor().setVoltage(voltage.in(Volts));
//                     mod4.getDriveMotor().setVoltage(voltage.in(Volts));
//                 },
//                         log -> {
//                             log.motor("Drive Motor of module number : 0 ")
//                                     .voltage(
//                                             m_appliedVoltage.mut_replace(
//                                                     mod1.getDriveMotor()
//                                                             .get()
//                                                             * RobotController
//                                                                     .getBatteryVoltage(),
//                                                     Volts))
//                                     .linearPosition(m_distance
//                                             .mut_replace(mod1
//                                                     .getDriveMotor()
//                                                     .getRotorPosition()
//                                                     .getValueAsDouble(),
//                                                     Meters))
//                                     .linearVelocity(
//                                             m_velocity.mut_replace(mod1
//                                                     .getDriveMotor()
//                                                     .getVelocity()
//                                                     .getValueAsDouble(),
//                                                     MetersPerSecond));
//                             log.motor("Drive Motor of module number : 1 ")
//                                     .voltage(
//                                             m_appliedVoltage.mut_replace(
//                                                     mod2.getDriveMotor()
//                                                             .get()
//                                                             * RobotController
//                                                                     .getBatteryVoltage(),
//                                                     Volts))
//                                     .linearPosition(m_distance
//                                             .mut_replace(mod2
//                                                     .getDriveMotor()
//                                                     .getRotorPosition()
//                                                     .getValueAsDouble(),
//                                                     Meters))
//                                     .linearVelocity(
//                                             m_velocity.mut_replace(mod2
//                                                     .getDriveMotor()
//                                                     .getVelocity()
//                                                     .getValueAsDouble(),
//                                                     MetersPerSecond));
//                             log.motor("Drive Motor of module number : 2 ")
//                                     .voltage(
//                                             m_appliedVoltage.mut_replace(
//                                                     mod3.getDriveMotor()
//                                                             .get()
//                                                             * RobotController
//                                                                     .getBatteryVoltage(),
//                                                     Volts))
//                                     .linearPosition(m_distance
//                                             .mut_replace(mod3
//                                                     .getDriveMotor()
//                                                     .getRotorPosition()
//                                                     .getValueAsDouble(),
//                                                     Meters))
//                                     .linearVelocity(
//                                             m_velocity.mut_replace(mod3
//                                                     .getDriveMotor()
//                                                     .getVelocity()
//                                                     .getValueAsDouble(),
//                                                     MetersPerSecond));
//                             log.motor("Drive Motor of module number : 3 ")
//                                     .voltage(
//                                             m_appliedVoltage.mut_replace(
//                                                     mod4.getDriveMotor()
//                                                             .get()
//                                                             * RobotController
//                                                                     .getBatteryVoltage(),
//                                                     Volts))
//                                     .linearPosition(m_distance
//                                             .mut_replace(mod4
//                                                     .getDriveMotor()
//                                                     .getRotorPosition()
//                                                     .getValueAsDouble(),
//                                                     Meters))
//                                     .linearVelocity(
//                                             m_velocity.mut_replace(mod4
//                                                     .getDriveMotor()
//                                                     .getVelocity()
//                                                     .getValueAsDouble(),
//                                                     MetersPerSecond));
//                         }, this));
//         return driveRoutine;
//     }

//     public SysIdRoutine getAngleSysIdRoutine() {
//         SwerveModule mod0 = mSwerveMods[SwerveMap.FrontLeftModule.kModuleNumber];
//         SwerveModule mod1 = mSwerveMods[SwerveMap.FrontRightModule.kModuleNumber];
//         SwerveModule mod2 = mSwerveMods[SwerveMap.BackLeftModule.kModuleNumber];
//         SwerveModule mod3 = mSwerveMods[SwerveMap.BackRightModule.kModuleNumber];
//         SysIdRoutine angleRoutine = new SysIdRoutine(new SysIdRoutine.Config(rampRate, stepVoltage, timeout),
//                 new SysIdRoutine.Mechanism((voltage) -> {
//                     mod0.getAngleMotor().setVoltage(voltage.in(Volts));
//                     mod1.getAngleMotor().setVoltage(voltage.in(Volts));
//                     mod2.getAngleMotor().setVoltage(voltage.in(Volts));
//                     mod3.getAngleMotor().setVoltage(voltage.in(Volts));
//                 },
//                         log -> {
//                             log.motor("Angle Motor of module number : 0 ")
//                                     .voltage(
//                                             m_appliedVoltage.mut_replace(
//                                                     mod0.getAngleMotor()
//                                                             .get()
//                                                             * RobotController
//                                                                     .getBatteryVoltage(),
//                                                     Volts))
//                                     .linearPosition(m_distance
//                                             .mut_replace(mod0
//                                                     .getAngleMotor()
//                                                     .getRotorPosition()
//                                                     .getValueAsDouble(),
//                                                     Meters))
//                                     .linearVelocity(
//                                             m_velocity.mut_replace(mod0
//                                                     .getAngleMotor()
//                                                     .getVelocity()
//                                                     .getValueAsDouble(),
//                                                     MetersPerSecond));
//                             log.motor("Angle Motor of module number : 1 ")
//                                     .voltage(
//                                             m_appliedVoltage.mut_replace(
//                                                     mod1.getAngleMotor()
//                                                             .get()
//                                                             * RobotController
//                                                                     .getBatteryVoltage(),
//                                                     Volts))
//                                     .linearPosition(m_distance
//                                             .mut_replace(mod1
//                                                     .getAngleMotor()
//                                                     .getRotorPosition()
//                                                     .getValueAsDouble(),
//                                                     Meters))
//                                     .linearVelocity(
//                                             m_velocity.mut_replace(mod1
//                                                     .getAngleMotor()
//                                                     .getVelocity()
//                                                     .getValueAsDouble(),
//                                                     MetersPerSecond));
//                             log.motor("Angle Motor of module number : 2 ")
//                                     .voltage(
//                                             m_appliedVoltage.mut_replace(
//                                                     mod2.getAngleMotor()
//                                                             .get()
//                                                             * RobotController
//                                                                     .getBatteryVoltage(),
//                                                     Volts))
//                                     .linearPosition(m_distance
//                                             .mut_replace(mod2
//                                                     .getAngleMotor()
//                                                     .getRotorPosition()
//                                                     .getValueAsDouble(),
//                                                     Meters))
//                                     .linearVelocity(
//                                             m_velocity.mut_replace(mod2
//                                                     .getAngleMotor()
//                                                     .getVelocity()
//                                                     .getValueAsDouble(),
//                                                     MetersPerSecond));
//                             log.motor("Angle Motor of module number : 3 ")
//                                     .voltage(
//                                             m_appliedVoltage.mut_replace(
//                                                     mod3.getAngleMotor()
//                                                             .get()
//                                                             * RobotController
//                                                                     .getBatteryVoltage(),
//                                                     Volts))
//                                     .linearPosition(m_distance
//                                             .mut_replace(mod3
//                                                     .getAngleMotor()
//                                                     .getRotorPosition()
//                                                     .getValueAsDouble(),
//                                                     Meters))
//                                     .linearVelocity(
//                                             m_velocity.mut_replace(mod3
//                                                     .getAngleMotor()
//                                                     .getVelocity()
//                                                     .getValueAsDouble(),
//                                                     MetersPerSecond));
//                         }, this));
//         return angleRoutine;
//     }

//     public Command sysIdQuasistatic(SysIdRoutine.Direction direction,
//             SysIdRoutine routine) {
//         return routine.quasistatic(direction);
//     }

//     /**
//      * Returns a command that will execute a dynamic test in the given direction.
//      *
//      * @param direction The direction (forward or reverse) to run the test in
//      */

//     public Command sysIdDynamic(SysIdRoutine.Direction direction, SysIdRoutine routine) {
//         return routine.dynamic(direction);
//     }

// }
