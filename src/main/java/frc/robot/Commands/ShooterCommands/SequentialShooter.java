package frc.robot.Commands.ShooterCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Commands.IntakeCommands.IntakeToggle;
import frc.robot.Commands.Transport.NeckEndToEndShooter;
import frc.robot.Commands.Transport.TransportStorage;
import frc.robot.Subsystems.NeckTransporter;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.StorageTransporter;
import frc.robot.Subsystems.intake.IntakeAxis;
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;

public class SequentialShooter {

        public static Command SequentialShoot(StorageTransporter storageTransporter, NeckTransporter neckTransport,
                        Shooter shooter, SpeedByTagSupplier speedByTagSupplier) {
                return SpinShooter.designetedVelocityToHubCommand(shooter, speedByTagSupplier)
                                .unless(() -> (shooter.getCurrentRps() > ShooterUtils.calculateTargetRPS(speedByTagSupplier)))
                                .andThen(Commands.parallel(
                                                new TransportStorage(storageTransporter),
                                                new NeckEndToEndShooter(neckTransport),
                                                SpinShooter.designetedVelocityToHubCommand(shooter,
                                                                speedByTagSupplier)));
        }

        public static Command SequentialShootWithIntakeAxis(StorageTransporter storageTransporter,
                        NeckTransporter neckTransport, Shooter shooter, SpeedByTagSupplier speedByTagSupplier,
                        IntakeAxis intakeAxis) {
                return SpinShooter.designetedVelocityToHubCommand(shooter, speedByTagSupplier)
                                .until(() -> (shooter.getCurrentRps() > ShooterUtils
                                                .calculateTargetRPS(speedByTagSupplier)))
                                .andThen(Commands.parallel(
                                                new TransportStorage(storageTransporter),
                                                new NeckEndToEndShooter(neckTransport),
                                                SpinShooter.designetedVelocityToHubCommand(shooter, speedByTagSupplier),
                                                Commands.repeatingSequence(
                                                                IntakeToggle.openCloseSelection(intakeAxis))));
        }
}
