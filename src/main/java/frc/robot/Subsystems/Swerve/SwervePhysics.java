// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Swerve;

import java.util.Arrays;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.FieldSimulationConstants;
import frc.robot.Constants.SimulationConstants.SwerveSimulationConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Utils.Simulation.FieldObstacles;
import frc.robot.Utils.Simulation.FieldObstacles.Box;

/**
 * Force-based planar swerve model. Wheel encoders can slip relative to the
 * chassis.
 *
 * <p>
 * Chain of cause and effect: motor voltage -> torque -> tire force -> chassis
 * acceleration -> actual field pose.
 *
 * <p>
 * Collisions with the walls and field elements, and the bump ramps, are optional (see
 * {@link #setObstacles}); hits are treated as perfectly inelastic. No
 * robot-to-robot contact, suspension, tipping or game-piece flight are modeled.
 *
 * <p>
 * Coordinate frames: the robot frame has +X forward and +Y left. The field
 * frame is the same as the pose estimator's. Angles are counter-clockwise
 * positive, in radians.
 */
public final class SwervePhysics {

    private static final int kModuleCount = 4;
    private static final double kGravity = 9.81; // m/s^2

    /* Robot parameters (fixed after construction) */
    private final DCMotor mDriveGearbox;
    private final Translation2d[] mModuleTranslations; // module positions relative to the robot center
    private final double mWheelRadius; // meters
    private final double mDriveGearRatio; // motor rotations per wheel rotation
    private final double mMassKg;
    private final double mMomentOfInertia; // kg*m^2 about the vertical axis
    private final double mWheelFriction; // coefficient of friction
    private final double mCurrentLimitAmps; // drive stator current limit

    /* Per-wheel state */
    private final double[] mWheelAngles = new double[kModuleCount]; // total wheel rotation, radians
    private final double[] mWheelSpeeds = new double[kModuleCount]; // wheel spin speed, rad/s
    private final double[] mSupplyCurrents = new double[kModuleCount]; // amps from the battery
    private final double[] mWheelSlips = new double[kModuleCount]; // wheel surface speed minus ground speed, m/s

    /* Chassis state (field frame) */
    private double mX; // meters
    private double mY; // meters
    private double mYaw; // radians
    private double mFieldVx; // m/s
    private double mFieldVy; // m/s
    private double mAngularVelocity; // rad/s

    private boolean mDriveCoast; // true if the drive motors coast (rather than brake) at zero output

    /* Optional field; null means no walls, obstacles or bumps */
    private FieldObstacles mObstacles;

    /** Creates the model using this robot's real drivetrain constants. */
    public SwervePhysics() {
        this(SwerveConstants.kDriveGearbox, SwerveConstants.kModuleTranslations,
                SwerveSimulationConstants.kWheelRadiusMeters, SwerveConstants.kDriveGearRatio,
                SwerveSimulationConstants.kMassKg, SwerveSimulationConstants.kMomentOfInertiaKgMetersSquared,
                SwerveConstants.kWheelCOF, SwerveConstants.kDriveStatorCurrentLimit);
    }

    /** Creates the model from explicit parameters (used by the standalone checks). */
    public SwervePhysics(DCMotor motor, Translation2d[] locations, double radius, double ratio,
            double mass, double moi, double friction, double currentLimit) {
        if (locations.length != kModuleCount || radius <= 0 || ratio <= 0 || mass <= 0 || moi <= 0) {
            throw new IllegalArgumentException("Invalid drivetrain physics parameters");
        }
        mDriveGearbox = motor;
        mModuleTranslations = locations.clone();
        mWheelRadius = radius;
        mDriveGearRatio = ratio;
        mMassKg = mass;
        mMomentOfInertia = moi;
        mWheelFriction = friction;
        mCurrentLimitAmps = currentLimit;
    }

    /**
     * Advances the chassis by one time step.
     *
     * @param driveVoltages voltage applied to each drive motor
     * @param steerAngles   each wheel's steering angle in radians (robot frame)
     * @param periodSeconds the length of the step in seconds
     */
    public void update(double[] driveVoltages, double[] steerAngles, double periodSeconds) {
        // Chassis velocity expressed in the robot frame.
        double cosHeading = Math.cos(mYaw);
        double sinHeading = Math.sin(mYaw);
        double bodyVelocityX = cosHeading * mFieldVx + sinHeading * mFieldVy;
        double bodyVelocityY = -sinHeading * mFieldVx + cosHeading * mFieldVy;

        double totalForceX = 0;
        double totalForceY = 0;
        double totalTorque = 0;
        // Each tire can push with at most friction * its share of the robot's weight.
        double maximumTireForce = mWheelFriction * mMassKg * kGravity / kModuleCount;

        for (int i = 0; i < kModuleCount; i++) {
            double cosSteeringAngle = Math.cos(steerAngles[i]);
            double sinSteeringAngle = Math.sin(steerAngles[i]);

            // Ground velocity under this wheel (chassis motion + rotation about the center).
            double moduleVelocityX = bodyVelocityX - mAngularVelocity * mModuleTranslations[i].getY();
            double moduleVelocityY = bodyVelocityY + mAngularVelocity * mModuleTranslations[i].getX();

            // Split it into rolling direction (longitudinal) and sideways (lateral).
            double longitudinalVelocity = moduleVelocityX * cosSteeringAngle + moduleVelocityY * sinSteeringAngle;
            double lateralVelocity = -moduleVelocityX * sinSteeringAngle + moduleVelocityY * cosSteeringAngle;

            // Slip = how much faster the wheel surface spins than the ground moves.
            // The tire pushes back in proportion to the slip (a simple linear tire model).
            mWheelSlips[i] = mWheelSpeeds[i] * mWheelRadius - longitudinalVelocity;
            double longitudinalForce = SwerveSimulationConstants.kTireStiffness * mWheelSlips[i];
            double lateralForce = -SwerveSimulationConstants.kTireStiffness * lateralVelocity;

            // Traction limit: scale both forces down if the tire would exceed its grip.
            double tractionScale = Math.min(1, maximumTireForce
                    / Math.max(1e-9, Math.hypot(longitudinalForce, lateralForce)));
            longitudinalForce *= tractionScale;
            lateralForce *= tractionScale;

            // Motor: voltage -> limited stator current -> battery current and wheel torque.
            // A coasting motor with no output is disconnected: no braking, only wheel friction.
            boolean coasting = mDriveCoast && Math.abs(driveVoltages[i]) < 0.01;
            double statorCurrent = coasting ? 0 : MathUtil.clamp(
                    mDriveGearbox.getCurrent(mWheelSpeeds[i] * mDriveGearRatio, driveVoltages[i]),
                    -mCurrentLimitAmps, mCurrentLimitAmps);
            mSupplyCurrents[i] = Math.max(0, statorCurrent * driveVoltages[i] / SimulationConstants.kNominalVoltage);
            double motorTorque = mDriveGearbox.getTorque(statorCurrent) * mDriveGearRatio
                    * SwerveSimulationConstants.kDriveEfficiency;
            if (coasting) {
                motorTorque -= SimulationConstants.kCoastWheelFrictionNmPerRadPerSecond * mWheelSpeeds[i];
            }

            // Wheel spin: motor torque speeds it up, the tire force slows it down.
            mWheelSpeeds[i] += (motorTorque - longitudinalForce * mWheelRadius)
                    / SwerveSimulationConstants.kWheelInertia * periodSeconds;
            mWheelAngles[i] += mWheelSpeeds[i] * periodSeconds;

            // Rotate the tire forces into the robot frame and add to the chassis totals.
            double moduleForceX = longitudinalForce * cosSteeringAngle - lateralForce * sinSteeringAngle;
            double moduleForceY = longitudinalForce * sinSteeringAngle + lateralForce * cosSteeringAngle;
            totalForceX += moduleForceX;
            totalForceY += moduleForceY;
            totalTorque += mModuleTranslations[i].getX() * moduleForceY - mModuleTranslations[i].getY() * moduleForceX;
        }

        // Newton's second law: forces -> acceleration -> velocity -> position.
        // Forces are in the robot frame, so rotate them into the field frame first.
        mFieldVx += (totalForceX * cosHeading - totalForceY * sinHeading) / mMassKg * periodSeconds;
        mFieldVy += (totalForceX * sinHeading + totalForceY * cosHeading) / mMassKg * periodSeconds;
        mAngularVelocity += totalTorque / mMomentOfInertia * periodSeconds;

        // Bumps: gravity pulls the robot down the ramp, slowing it going up and
        // speeding it up going down.
        if (mObstacles != null) {
            mFieldVx -= mObstacles.getBumpSlopeSign(mX, mY) * kGravity
                    * Math.sin(FieldSimulationConstants.kBumpAngleRadians) * periodSeconds;
        }

        mX += mFieldVx * periodSeconds;
        mY += mFieldVy * periodSeconds;
        mYaw += mAngularVelocity * periodSeconds;
        collideWithObstacles();
    }

    /**
     * Pushes the chassis out of every wall and field element it overlaps and
     * removes the velocity pointing into them (a perfectly inelastic hit). A robot
     * driving diagonally into a wall therefore stops against it but slides along
     * it, and one that starts inside an obstacle is pushed out.
     */
    private void collideWithObstacles() {
        if (mObstacles == null) {
            return;
        }
        for (Box obstacle : mObstacles.getSolids()) {
            Translation2d pushOut = FieldObstacles.getRectanglePushOut(mX, mY, mYaw,
                    SwerveSimulationConstants.kCollisionLengthMeters / 2,
                    SwerveSimulationConstants.kCollisionWidthMeters / 2, obstacle);
            if (pushOut == null) {
                continue;
            }
            mX += pushOut.getX();
            mY += pushOut.getY();
            double normalX = pushOut.getX() / pushOut.getNorm();
            double normalY = pushOut.getY() / pushOut.getNorm();
            double intoObstacle = mFieldVx * normalX + mFieldVy * normalY;
            if (intoObstacle < 0) {
                mFieldVx -= intoObstacle * normalX;
                mFieldVy -= intoObstacle * normalY;
            }
        }
    }

    /** Turns on collisions and bumps using the given field. */
    public void setObstacles(FieldObstacles obstacles) {
        mObstacles = obstacles;
    }

    /** Sets whether the drive motors coast or brake when their output is zero. */
    public void setDriveCoast(boolean coast) {
        mDriveCoast = coast;
    }

    /** Height of the chassis above the floor: 0 normally, higher while on a bump. */
    public double getHeightMeters() {
        return mObstacles != null ? mObstacles.getBumpHeight(mX, mY) : 0;
    }

    /** Nose-up tilt in WPILib's convention (positive is nose down), from the slope under the chassis. */
    public double getPitchRadians() {
        return -Math.atan(getBumpSlopeAlong(Math.cos(mYaw)));
    }

    /** Roll in WPILib's convention (positive lifts the left side), from the slope under the chassis. */
    public double getRollRadians() {
        return Math.atan(getBumpSlopeAlong(-Math.sin(mYaw)));
    }

    /** The floor's slope along a direction whose X component is the given cosine (bumps only slope along X). */
    private double getBumpSlopeAlong(double directionX) {
        return mObstacles != null ? mObstacles.getBumpSlope(mX, mY) * directionX : 0;
    }

    /** Teleport for a PathPlanner starting pose; leave encoder distances continuous. */
    public void resetPose(Pose2d pose) {
        mX = pose.getX();
        mY = pose.getY();
        mYaw = pose.getRotation().getRadians();
        mFieldVx = 0;
        mFieldVy = 0;
        mAngularVelocity = 0;
        Arrays.fill(mWheelSpeeds, 0);
    }

    /** The actual (not estimated) robot pose on the field. */
    public Pose2d getPose() {
        return new Pose2d(mX, mY, new Rotation2d(mYaw));
    }

    /** Actual robot heading in radians. */
    public double getYawRadians() {
        return mYaw;
    }

    /** Actual field-frame velocity components in meters per second. */
    public double getFieldVelocityX() {
        return mFieldVx;
    }

    public double getFieldVelocityY() {
        return mFieldVy;
    }

    /** Actual turn rate in radians per second. */
    public double getAngularVelocityRadiansPerSecond() {
        return mAngularVelocity;
    }

    /** Actual ground speed in meters per second. */
    public double getSpeedMetersPerSecond() {
        return Math.hypot(mFieldVx, mFieldVy);
    }

    /** Total rotation of the given wheel, in wheel rotations. */
    public double getWheelPositionRotations(int i) {
        return mWheelAngles[i] / (2 * Math.PI);
    }

    /** Spin speed of the given wheel, in wheel rotations per second. */
    public double getWheelVelocityRps(int i) {
        return mWheelSpeeds[i] / (2 * Math.PI);
    }

    /** Slip of the given wheel in meters per second (0 means perfect grip). */
    public double getWheelSlipMetersPerSecond(int i) {
        return mWheelSlips[i];
    }

    /** Total battery current drawn by all four drive motors, in amps. */
    public double getSupplyCurrentAmps() {
        return Arrays.stream(mSupplyCurrents).sum();
    }
}
