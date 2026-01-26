 package frc.robot.Commands.SwerveCommands;

import frc.robot.RobotMap;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.Swerve.SwerveConstants;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;

public class TeleopDrive extends Command {
    private Swerve mSwerve;
    private DoubleSupplier mTranslationSupplier;  
    private DoubleSupplier mStrafeSupplier;
    private DoubleSupplier mRotationSupplier;
    private BooleanSupplier mRobotCentricSupplier;

    public TeleopDrive(Swerve swerve, DoubleSupplier translationSupplier, DoubleSupplier strafeSupplier,
            DoubleSupplier rotationSupplier, BooleanSupplier robotCentricSupplier) {
        mSwerve = swerve;
        addRequirements(mSwerve);

        this.mTranslationSupplier = translationSupplier;
        this.mStrafeSupplier = strafeSupplier;
        this.mRotationSupplier = rotationSupplier;
        this.mRobotCentricSupplier = robotCentricSupplier;
    }

    private Translation2d getTranslation() {
        double translationVal = MathUtil.applyDeadband(mTranslationSupplier.getAsDouble(), RobotMap.ControllerMap.kStickDeadband);
        double strafeVal = MathUtil.applyDeadband(mStrafeSupplier.getAsDouble(), RobotMap.ControllerMap.kStickDeadband);

        return new Translation2d(translationVal, strafeVal).times(SwerveConstants.kMaxSpeed);
    }

    private double getRotation() {
        double rotationVal = MathUtil.applyDeadband(mRotationSupplier.getAsDouble(), RobotMap.ControllerMap.kStickDeadband);

        return rotationVal * SwerveConstants.kMaxAngularVelocity;
    }

    private boolean isFieldRelative() {
        return !mRobotCentricSupplier.getAsBoolean();
    }

    @Override
    public void execute() {
        // Drive
        mSwerve.drive(
                getTranslation(),
                getRotation(),
                isFieldRelative(),
                true);
    }
}