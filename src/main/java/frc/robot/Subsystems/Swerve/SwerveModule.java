package frc.robot.Subsystems.Swerve;


import frc.lib.io.ModuleIOInputsAutoLogged;
import frc.lib.io.ModuleIO;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.lib.math.Conversions;
import frc.robot.Constants.SwerveConstants;

/** One swerve module. All hardware access goes through {@link ModuleIO}. */
public class SwerveModule {
    public final int mModuleNumber;
    private final ModuleIO mIO;
    private final ModuleIOInputsAutoLogged mInputs = new ModuleIOInputsAutoLogged();

    private final SimpleMotorFeedforward mDriveFeedForward = new SimpleMotorFeedforward(SwerveConstants.kDriveKS,
            SwerveConstants.kDriveKV, SwerveConstants.kDriveKA);

    public SwerveModule(int moduleNumber, ModuleIO io) {
        mModuleNumber = moduleNumber;
        mIO = io;
        mIO.updateInputs(mInputs);
    }

    /** Reads the module's sensors. Called by Swerve.periodic before anything uses them. */
    public void updateInputs() {
        mIO.updateInputs(mInputs);
        Logger.processInputs("Swerve/Module" + mModuleNumber, mInputs);
    }

    @SuppressWarnings("deprecation")
    public void setModuleState(SwerveModuleState desiredState) {
        desiredState = SwerveModuleState.optimize(desiredState, getState().angle);
        mIO.setTurnPosition(desiredState.angle.getRotations());
        setSpeed(desiredState);
    }

    private void setSpeed(SwerveModuleState desiredState) {
        mIO.setDriveVelocity(
                Conversions.MPSToRPS(desiredState.speedMetersPerSecond, SwerveConstants.kWheelCircumference),
                mDriveFeedForward.calculate(desiredState.speedMetersPerSecond));
    }

    public Rotation2d getCANcoder() {
        return Rotation2d.fromRotations(mInputs.cancoderRotations);
    }

    public void resetToAbsolute() {
        mIO.resetToAbsolute();
    }

    public SwerveModuleState getState() {
        double velocity = Conversions.RPSToMPS(mInputs.driveVelocityRps, SwerveConstants.kWheelCircumference);
        return new SwerveModuleState(velocity, Rotation2d.fromRotations(mInputs.turnPositionRotations));
    }

    public SwerveModulePosition getPosition() {
        double distance = Conversions.rotationsToMeters(mInputs.drivePositionRotations,
                SwerveConstants.kWheelCircumference);
        return new SwerveModulePosition(distance, Rotation2d.fromRotations(mInputs.turnPositionRotations));
    }

    /** Battery current drawn by the drive motor, in amps. */
    public double getDriveSupplyCurrentAmps() {
        return mInputs.driveSupplyCurrentAmps;
    }
}
