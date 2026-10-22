// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.Simulation;

import java.util.Arrays;
import java.util.List;
import java.util.function.DoubleConsumer;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.Constants.SimulationConstants.ShooterSimulationConstants;
import frc.robot.Constants.SimulationConstants.SwerveSimulationConstants;
import frc.robot.Subsystems.Swerve.SwervePhysics;
import frc.robot.Utils.Simulation.FieldObstacles.Box;

/**
 * Fuel (the game's balls) on the field and in the robot.
 *
 * <p>
 * A ball on the floor rolls and slowly stops, bounces off the walls and field
 * elements, off other balls, and gets pushed around by the robot. Balls that
 * touch the front of the robot while the intake is out and the rollers are
 * running are picked up and counted as held.
 *
 * <p>
 * When the neck feeds the shooter while the flywheel is spinning, held balls
 * are launched out of the shooter in the direction the turret points. They fly
 * through the air, bounce off anything taller than they are, score if they
 * drop into a hub from above, and otherwise land and roll like any other ball.
 *
 * <p>
 * The robot never loses its starting preload: it begins the match holding
 * {@link FuelSimulationConstants#kStartingHeldCount} balls.
 */
public final class FuelSimulation {

    /** What the intake is doing, sampled once per robot loop. */
    public record IntakeState(boolean armOut, boolean rollersPullingIn, Translation3d roller) {
    }

    /**
     * A moving part of the robot that balls bounce off, as a rectangle seen from above plus a height range.
     * Positions are in the robot frame (+X forward, +Y left), meters.
     *
     * @param x          center X
     * @param y          center Y
     * @param halfLength half its size along its own forward direction
     * @param halfWidth  half its size sideways
     * @param yawRadians how far it is turned relative to the robot
     * @param minZ       its lowest point above the floor
     * @param maxZ       its highest point above the floor
     * @param blocksInsideBalls true if it also stops the balls resting on the belts inside the robot (a solid
     *                          part inside the body, such as the turret)
     */
    public record Collider(double x, double y, double halfLength, double halfWidth, double yawRadians, double minZ,
            double maxZ, boolean blocksInsideBalls) {

        /** A part that only affects balls outside the robot's body. */
        public Collider(double x, double y, double halfLength, double halfWidth, double yawRadians, double minZ,
                double maxZ) {
            this(x, y, halfLength, halfWidth, yawRadians, minZ, maxZ, false);
        }
    }

    /** What the shooter is doing, sampled once per robot loop. */
    public record ShooterState(double flywheelRps, double turretAngleRadians, Translation3d turretPivot,
            boolean feeding, boolean storageFeeding) {
    }

    /* Collision grid: balls are sorted into square cells so only neighbours are compared */
    /**
     * The robot's body as walls (the bumpers) seen from above, each {centerX, centerY, halfLength, halfWidth} in
     * the robot frame. The inside is empty, and the front wall has a gap where the intake opens.
     */
    private static final double[][] kBodyWalls = createBodyWalls();

    private static double[][] createBodyWalls() {
        double halfLength = SwerveSimulationConstants.kCollisionLengthMeters / 2;
        double halfWidth = SwerveSimulationConstants.kCollisionWidthMeters / 2;
        double thickness = SwerveSimulationConstants.kBumperThicknessMeters;
        double gapLeft = FuelSimulationConstants.kIntakeCenterSideMeters + FuelSimulationConstants.kIntakeHalfWidthMeters;
        double gapRight = FuelSimulationConstants.kIntakeCenterSideMeters - FuelSimulationConstants.kIntakeHalfWidthMeters;
        double frontX = halfLength - thickness / 2;
        return new double[][] {
                // back, left and right walls
                { -frontX, 0, thickness / 2, halfWidth },
                { 0, halfWidth - thickness / 2, halfLength, thickness / 2 },
                { 0, -(halfWidth - thickness / 2), halfLength, thickness / 2 },
                // the front wall in two pieces, either side of the intake opening
                { frontX, (gapLeft + halfWidth) / 2, thickness / 2, (halfWidth - gapLeft) / 2 },
                { frontX, (-halfWidth + gapRight) / 2, thickness / 2, (gapRight + halfWidth) / 2 }
        };
    }

    /** The body walls plus a retaining piece across the intake opening, so balls inside don't roll out of it. */
    private static final double[][] kInsideWalls = createInsideWalls();

    private static double[][] createInsideWalls() {
        double halfLength = SwerveSimulationConstants.kCollisionLengthMeters / 2;
        double thickness = SwerveSimulationConstants.kBumperThicknessMeters;
        double gapLeft = FuelSimulationConstants.kIntakeCenterSideMeters + FuelSimulationConstants.kIntakeHalfWidthMeters;
        double gapRight = FuelSimulationConstants.kIntakeCenterSideMeters - FuelSimulationConstants.kIntakeHalfWidthMeters;
        double[][] walls = new double[kBodyWalls.length + 1][];
        System.arraycopy(kBodyWalls, 0, walls, 0, kBodyWalls.length);
        walls[kBodyWalls.length] = new double[] { halfLength - thickness / 2, (gapLeft + gapRight) / 2, thickness / 2,
                (gapLeft - gapRight) / 2 };
        return walls;
    }

    private static final double kCellSizeMeters = 2 * FuelSimulationConstants.kRadiusMeters;
    private static final int kGridColumns = (int) Math.ceil(FieldConstants.kLengthMeters / kCellSizeMeters) + 1;
    private static final int kGridRows = (int) Math.ceil(FieldConstants.kWidthMeters / kCellSizeMeters) + 1;

    private final Supplier<SwervePhysics> mChassisSupplier;
    private final Supplier<IntakeState> mIntakeSupplier;
    private final Supplier<ShooterState> mShooterSupplier;
    private final Supplier<List<Collider>> mColliderSupplier;
    private DoubleConsumer mShotListener = fraction -> {
    };
    private final FieldObstacles mObstacles;

    /* Ball state, one entry per ball slot. A slot is free while its ball is not on the field. */
    private final int mBallCount;
    private final double[] mX;
    private final double[] mY;
    private final double[] mZ;
    private final double[] mVx;
    private final double[] mVy;
    private final double[] mVz;
    private final boolean[] mOnField;
    private final boolean[] mAirborne;
    private final boolean[] mInRobot; // resting on the belts inside the robot
    private final double[] mLaunchGrace; // seconds after launch during which a ball ignores the moving parts
    private int mStorageCount = FuelSimulationConstants.kStartingStorageCount;
    private int mNeckCount = FuelSimulationConstants.kStartingNeckCount;
    private double mSecondsSinceTransfer;
    private int mScoredCount;
    private double mSecondsSinceLaunch = FuelSimulationConstants.kFeedPeriodSeconds;
    // Balls are only published when something changed, to keep log traffic low.
    private boolean mNeedsPublish = true;
    private String mShotStatus = "";
    private String mIntakeStatus = "";

    /* Collision grid storage (linked lists of ball indices, no allocation per step) */
    private final int[] mCellHead = new int[kGridColumns * kGridRows];
    private final int[] mNextInCell;

    /**
     * @param chassisSupplier      the simulated chassis (may return null before the drivetrain exists)
     * @param intakeSupplier       the intake's current state
     * @param shooterSupplier      the shooter's current state
     * @param colliderSupplier     the moving parts (turret, intake arm, ...) balls bounce off
     * @param obstacles            the walls and field elements balls bounce off
     */
    public FuelSimulation(Supplier<SwervePhysics> chassisSupplier, Supplier<IntakeState> intakeSupplier,
            Supplier<ShooterState> shooterSupplier, Supplier<List<Collider>> colliderSupplier,
            FieldObstacles obstacles) {
        mColliderSupplier = colliderSupplier;
        mChassisSupplier = chassisSupplier;
        mIntakeSupplier = intakeSupplier;
        mShooterSupplier = shooterSupplier;
        mObstacles = obstacles;

        // Room for the balls on the field plus everything the robot can carry or shoot.
        int startingFieldBalls = FuelSimulationConstants.kStartRows * FuelSimulationConstants.kStartColumns;
        mBallCount = startingFieldBalls + FuelSimulationConstants.kStorageCapacity
                + FuelSimulationConstants.kStartingHeldCount;
        mX = new double[mBallCount];
        mY = new double[mBallCount];
        mZ = new double[mBallCount];
        mVx = new double[mBallCount];
        mVy = new double[mBallCount];
        mVz = new double[mBallCount];
        mOnField = new boolean[mBallCount];
        mAirborne = new boolean[mBallCount];
        mInRobot = new boolean[mBallCount];
        mLaunchGrace = new double[mBallCount];
        mNextInCell = new int[mBallCount];
        placeStartingBalls();
    }

    /** Lays the balls out in a block centered on the neutral zone. */
    private void placeStartingBalls() {
        double spacing = FuelSimulationConstants.kStartSpacingMeters;
        double startX = FieldConstants.kLengthMeters / 2 - (FuelSimulationConstants.kStartColumns - 1) * spacing / 2;
        double startY = FieldConstants.kWidthMeters / 2 - (FuelSimulationConstants.kStartRows - 1) * spacing / 2;
        for (int row = 0; row < FuelSimulationConstants.kStartRows; row++) {
            for (int column = 0; column < FuelSimulationConstants.kStartColumns; column++) {
                int ball = row * FuelSimulationConstants.kStartColumns + column;
                mX[ball] = startX + column * spacing;
                mY[ball] = startY + row * spacing;
                mZ[ball] = FuelSimulationConstants.kRadiusMeters;
                mOnField[ball] = true;
            }
        }
    }

    /** Called once per robot loop, after the drivetrain has been simulated. */
    public void update() {
        updatePhysics();
        if (mNeedsPublish) {
            publish();
            mNeedsPublish = false;
        }
        // The balls inside the robot ride along with it, so they are published every loop (20 ms).
        Logger.recordOutput(SimulationKeyConstants.kFuelHeldPosesKey, heldPoses());
    }

    /** Runs the physics for one robot loop without publishing anything. */
    public void updatePhysics() {
        for (int ball = 0; ball < mBallCount; ball++) {
            mLaunchGrace[ball] = Math.max(0, mLaunchGrace[ball] - SimulationConstants.kLoopPeriodSeconds);
        }
        mStorageCount = countBallsInside();
        int heldBefore = mStorageCount + mNeckCount;
        int scoredBefore = mScoredCount;
        transferBalls(SimulationConstants.kLoopPeriodSeconds);
        launchBalls(SimulationConstants.kLoopPeriodSeconds);
        double period = SimulationConstants.kLoopPeriodSeconds / FuelSimulationConstants.kSubstepCount;
        for (int step = 0; step < FuelSimulationConstants.kSubstepCount; step++) {
            move(period);
            collideBalls();
            collideWithObstacles();
            collideWithRobot();
            moveBallsInRobot(period);
        }
        mStorageCount = countBallsInside();
        if (mStorageCount + mNeckCount != heldBefore || mScoredCount != scoredBefore) {
            mNeedsPublish = true;
        }
    }

    /** Half the inside of the robot, from the bumpers' inner edge (robot frame, meters). */
    private static double getInteriorHalfLength() {
        return SwerveSimulationConstants.kCollisionLengthMeters / 2 - SwerveSimulationConstants.kBumperThicknessMeters;
    }

    private static double getInteriorHalfWidth() {
        return SwerveSimulationConstants.kCollisionWidthMeters / 2 - SwerveSimulationConstants.kBumperThicknessMeters;
    }

    /** True if a point given in the robot frame is inside the bumpers. */
    private static boolean isInsideRobot(double localX, double localY) {
        return Math.abs(localX) < getInteriorHalfLength() && Math.abs(localY) < getInteriorHalfWidth();
    }

    /** How many balls are on the floor inside the robot. */
    private int countBallsInside() {
        SwervePhysics chassis = mChassisSupplier.get();
        if (chassis == null) {
            return 0;
        }
        int count = 0;
        for (int ball = 0; ball < mBallCount; ball++) {
            if (mOnField[ball] && mInRobot[ball]) {
                count++;
            }
        }
        return count;
    }

    private boolean isBallInsideRobot(int ball, Pose2d pose) {
        double dx = mX[ball] - pose.getX();
        double dy = mY[ball] - pose.getY();
        double localX = dx * pose.getRotation().getCos() + dy * pose.getRotation().getSin();
        double localY = -dx * pose.getRotation().getSin() + dy * pose.getRotation().getCos();
        return isInsideRobot(localX, localY);
    }

    /**
     * The balls inside the robot sit on the belts, stack on top of each other, and are held in by the
     * walls, up to the walls' top. They fall under gravity, are carried along with the robot, and push
     * each other apart in three dimensions, so they fill the space from the belts up.
     */
    private void moveBallsInRobot(double period) {
        SwervePhysics chassis = mChassisSupplier.get();
        if (chassis == null) {
            return;
        }
        double radius = FuelSimulationConstants.kRadiusMeters;
        double beltFloor = FuelSimulationConstants.kBeltHeightMeters + radius;
        double robotVx = chassis.getFieldVelocityX();
        double robotVy = chassis.getFieldVelocityY();
        double drag = Math.exp(-FuelSimulationConstants.kBeltDragPerSecond * period);
        for (int ball = 0; ball < mBallCount; ball++) {
            if (!mOnField[ball] || !mInRobot[ball]) {
                continue;
            }
            mNeedsPublish = true;
            mVz[ball] -= FuelSimulationConstants.kGravityMetersPerSecondSquared * period;
            // The belts carry a ball along with the robot, so its speed settles toward the robot's own.
            mVx[ball] = robotVx + (mVx[ball] - robotVx) * drag;
            mVy[ball] = robotVy + (mVy[ball] - robotVy) * drag;
            mX[ball] += mVx[ball] * period;
            mY[ball] += mVy[ball] * period;
            mZ[ball] += mVz[ball] * period;
            if (mZ[ball] < beltFloor) {
                mZ[ball] = beltFloor;
                mVz[ball] = mVz[ball] < -0.5 ? -mVz[ball] * FuelSimulationConstants.kInsideBallRestitution : 0;
            }
        }
        // Balls push each other apart in three dimensions (two passes so stacks settle).
        double diameter = 2 * radius;
        for (int pass = 0; pass < 2; pass++) {
            for (int first = 0; first < mBallCount; first++) {
                if (!mOnField[first] || !mInRobot[first]) {
                    continue;
                }
                for (int second = first + 1; second < mBallCount; second++) {
                    if (!mOnField[second] || !mInRobot[second]) {
                        continue;
                    }
                    double dx = mX[second] - mX[first];
                    double dy = mY[second] - mY[first];
                    double dz = mZ[second] - mZ[first];
                    double distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
                    if (distance >= diameter) {
                        continue;
                    }
                    // Two balls at the same spot: separate them straight up.
                    double nx = distance > 1e-9 ? dx / distance : 0;
                    double ny = distance > 1e-9 ? dy / distance : 0;
                    double nz = distance > 1e-9 ? dz / distance : 1;
                    double overlap = diameter - distance;
                    mX[first] -= nx * overlap / 2;
                    mY[first] -= ny * overlap / 2;
                    mZ[first] -= nz * overlap / 2;
                    mX[second] += nx * overlap / 2;
                    mY[second] += ny * overlap / 2;
                    mZ[second] += nz * overlap / 2;
                    double approach = (mVx[second] - mVx[first]) * nx + (mVy[second] - mVy[first]) * ny
                            + (mVz[second] - mVz[first]) * nz;
                    if (approach < 0) {
                        double impulse = -(1 + FuelSimulationConstants.kInsideBallRestitution) * approach / 2;
                        mVx[first] -= impulse * nx;
                        mVy[first] -= impulse * ny;
                        mVz[first] -= impulse * nz;
                        mVx[second] += impulse * nx;
                        mVy[second] += impulse * ny;
                        mVz[second] += impulse * nz;
                    }
                }
            }
            for (int ball = 0; ball < mBallCount; ball++) {
                if (mOnField[ball] && mInRobot[ball] && mZ[ball] < beltFloor) {
                    mZ[ball] = beltFloor;
                    mVz[ball] = Math.max(0, mVz[ball]);
                }
            }
        }
        // Solid parts inside the body (the turret) stop these balls too, and nothing can go under them.
        List<Collider> colliders = mColliderSupplier.get();
        for (int ball = 0; ball < mBallCount; ball++) {
            if (!mOnField[ball] || !mInRobot[ball]) {
                continue;
            }
            for (Collider collider : colliders) {
                if (collider.blocksInsideBalls() && mZ[ball] - radius < collider.maxZ()
                        && mZ[ball] + radius > collider.minZ()) {
                    collideWithBox(ball, chassis, collider.x(), collider.y(), collider.yawRadians(),
                            collider.halfLength(), collider.halfWidth());
                }
            }
        }
        // The walls hold the balls in, up to their top; a ball that gets over the top falls out.
        Pose2d pose = chassis.getPose();
        for (int ball = 0; ball < mBallCount; ball++) {
            if (!mOnField[ball] || !mInRobot[ball]) {
                continue;
            }
            if (mZ[ball] - radius < FuelSimulationConstants.kInsideWallTopMeters) {
                for (double[] wall : kInsideWalls) {
                    collideWithBox(ball, chassis, wall[0], wall[1], 0, wall[2], wall[3]);
                }
            }
            if (!isBallInsideRobot(ball, pose)) {
                mInRobot[ball] = false;
                mAirborne[ball] = true;
            }
        }
    }

    /** Takes one ball off the floor inside the robot (it goes up into the neck). Returns false if none. */
    private boolean removeOneBallInside() {
        SwervePhysics chassis = mChassisSupplier.get();
        if (chassis == null) {
            return false;
        }
        // The ball closest to where the transport leaves the storage (the end of the ball path) goes first.
        Pose2d pose = chassis.getPose();
        Translation3d exit = FuelSimulationConstants.kBallPath[FuelSimulationConstants.kBallPath.length - 1];
        int best = -1;
        double bestDistance = Double.MAX_VALUE;
        for (int ball = 0; ball < mBallCount; ball++) {
            if (mOnField[ball] && mInRobot[ball]) {
                double dx = mX[ball] - pose.getX();
                double dy = mY[ball] - pose.getY();
                double localX = dx * pose.getRotation().getCos() + dy * pose.getRotation().getSin();
                double localY = -dx * pose.getRotation().getSin() + dy * pose.getRotation().getCos();
                double distance = Math.hypot(localX - exit.getX(), localY - exit.getY());
                if (distance < bestDistance) {
                    bestDistance = distance;
                    best = ball;
                }
            }
        }
        if (best < 0) {
            return false;
        }
        mOnField[best] = false;
        mInRobot[best] = false;
        return true;
    }

    /** Puts a ball just inside the front of the robot, moving inward, as if the roller pulled it in. */
    private void pullBallIn(int ball, SwervePhysics chassis, double localY) {
        Pose2d pose = chassis.getPose();
        double cos = pose.getRotation().getCos();
        double sin = pose.getRotation().getSin();
        double radius = FuelSimulationConstants.kRadiusMeters;
        double x = getInteriorHalfLength() - radius - 0.02;
        double sideRoom = getInteriorHalfWidth() - radius;
        double y = Math.max(-sideRoom, Math.min(sideRoom, localY));
        mX[ball] = pose.getX() + x * cos - y * sin;
        mY[ball] = pose.getY() + x * sin + y * cos;
        // It drops onto the belts, which are higher than the floor.
        mZ[ball] = FuelSimulationConstants.kBeltHeightMeters + radius + 0.03;
        double speed = FuelSimulationConstants.kPullInSpeedMetersPerSecond;
        mVx[ball] = chassis.getFieldVelocityX() - speed * cos;
        mVy[ball] = chassis.getFieldVelocityY() - speed * sin;
        mVz[ball] = 0;
        mAirborne[ball] = false;
        mInRobot[ball] = true;
    }

    /** While the storage transporter runs, it moves one ball at a time from the storage into the neck. */
    private void transferBalls(double period) {
        ShooterState shooter = mShooterSupplier.get();
        if (shooter == null || !shooter.storageFeeding() || mStorageCount == 0
                || mNeckCount >= FuelSimulationConstants.kNeckCapacity) {
            mSecondsSinceTransfer = 0;
            return;
        }
        mSecondsSinceTransfer += period;
        if (mSecondsSinceTransfer >= FuelSimulationConstants.kTransferPeriodSeconds) {
            mSecondsSinceTransfer = 0;
            if (removeOneBallInside()) {
                mStorageCount--;
                mNeckCount++;
            }
        }
    }

    /** Shoots a held ball at a steady rate while the neck feeds a spinning flywheel. */
    private void launchBalls(double period) {
        SwervePhysics chassis = mChassisSupplier.get();
        ShooterState shooter = mShooterSupplier.get();
        mSecondsSinceLaunch += period;
        if (chassis == null || shooter == null) {
            return;
        }
        // Say on the dashboard why nothing is being shot (the first thing that is missing).
        String previousStatus = mShotStatus;
        if (!shooter.feeding()) {
            mShotStatus = "Neck is not feeding the shooter";
        } else if (mNeckCount == 0) {
            mShotStatus = "No ball in the neck";
        } else if (shooter.flywheelRps() < FuelSimulationConstants.kMinimumFlywheelRps) {
            mShotStatus = "Flywheel too slow: " + Math.round(shooter.flywheelRps()) + " rps";
        } else {
            mShotStatus = "Shooting";
        }
        if (!mShotStatus.equals(previousStatus)) {
            mNeedsPublish = true;
        }
        if (!mShotStatus.equals("Shooting") || mSecondsSinceLaunch < FuelSimulationConstants.kFeedPeriodSeconds) {
            return;
        }
        int slot = findFreeSlot();
        if (slot < 0) {
            return;
        }
        mSecondsSinceLaunch = 0;
        mNeckCount--;

        // Start at the turret, in field coordinates, then fire along the turret's heading.
        Pose2d pose = chassis.getPose();
        double cos = pose.getRotation().getCos();
        double sin = pose.getRotation().getSin();
        Translation3d pivot = shooter.turretPivot();
        double heading = pose.getRotation().getRadians() + shooter.turretAngleRadians();
        mX[slot] = pose.getX() + pivot.getX() * cos - pivot.getY() * sin;
        mY[slot] = pose.getY() + pivot.getX() * sin + pivot.getY() * cos;
        mZ[slot] = pivot.getZ();

        // The ball leaves at a fraction of the flywheel's surface speed, at the fixed launch angle,
        // on top of the robot's own motion.
        double exitSpeed = 2 * Math.PI * shooter.flywheelRps() * FuelSimulationConstants.kFlywheelRadiusMeters
                * FuelSimulationConstants.kExitSpeedRatio;
        double horizontalSpeed = exitSpeed * Math.cos(FuelSimulationConstants.kLaunchAngleRadians);
        mVx[slot] = horizontalSpeed * Math.cos(heading) + chassis.getFieldVelocityX();
        mVy[slot] = horizontalSpeed * Math.sin(heading) + chassis.getFieldVelocityY();
        mVz[slot] = exitSpeed * Math.sin(FuelSimulationConstants.kLaunchAngleRadians);
        mOnField[slot] = true;
        mInRobot[slot] = false;
        mShotListener.accept(ShooterSimulationConstants.kBallDragFraction);
        mLaunchGrace[slot] = FuelSimulationConstants.kLaunchGraceSeconds;
        mAirborne[slot] = true;
    }

    private int findFreeSlot() {
        for (int ball = 0; ball < mBallCount; ball++) {
            if (!mOnField[ball]) {
                return ball;
            }
        }
        return -1;
    }

    /**
     * Moves every ball. Balls on the floor slow down as they roll on the carpet.
     * Balls in the air fall under gravity and bounce when they hit the floor.
     */
    private void move(double period) {
        double deceleration = FuelSimulationConstants.kRollingDecelerationMetersPerSecondSquared * period;
        double radius = FuelSimulationConstants.kRadiusMeters;
        for (int ball = 0; ball < mBallCount; ball++) {
            if (!mOnField[ball] || mInRobot[ball]) {
                continue;
            }
            if (mAirborne[ball] || mVx[ball] != 0 || mVy[ball] != 0) {
                mNeedsPublish = true;
            }
            if (mAirborne[ball]) {
                mVz[ball] -= FuelSimulationConstants.kGravityMetersPerSecondSquared * period;
                mZ[ball] += mVz[ball] * period;
                if (mZ[ball] <= radius) {
                    mZ[ball] = radius;
                    if (Math.abs(mVz[ball]) > 1.0) {
                        mVz[ball] = -mVz[ball] * FuelSimulationConstants.kFloorRestitution;
                    } else {
                        // Too slow to bounce again: it lands and starts rolling.
                        mVz[ball] = 0;
                        mAirborne[ball] = false;
                    }
                }
            } else {
                double speed = Math.hypot(mVx[ball], mVy[ball]);
                if (speed <= deceleration) {
                    mVx[ball] = 0;
                    mVy[ball] = 0;
                } else {
                    double scale = (speed - deceleration) / speed;
                    mVx[ball] *= scale;
                    mVy[ball] *= scale;
                }
            }
            mX[ball] += mVx[ball] * period;
            mY[ball] += mVy[ball] * period;
        }
    }

    /** Ball against ball (floor balls only): push apart and exchange velocity along the line between them. */
    private void collideBalls() {
        Arrays.fill(mCellHead, -1);
        for (int ball = 0; ball < mBallCount; ball++) {
            if (mOnField[ball] && !mAirborne[ball] && !mInRobot[ball]) {
                int cell = getCell(mX[ball], mY[ball]);
                mNextInCell[ball] = mCellHead[cell];
                mCellHead[cell] = ball;
            }
        }
        double diameter = 2 * FuelSimulationConstants.kRadiusMeters;
        for (int ball = 0; ball < mBallCount; ball++) {
            if (!mOnField[ball] || mAirborne[ball] || mInRobot[ball]) {
                continue;
            }
            int column = getColumn(mX[ball]);
            int row = getRow(mY[ball]);
            // Check this ball's cell and the 8 around it.
            for (int rowOffset = -1; rowOffset <= 1; rowOffset++) {
                for (int columnOffset = -1; columnOffset <= 1; columnOffset++) {
                    int neighbourColumn = column + columnOffset;
                    int neighbourRow = row + rowOffset;
                    if (neighbourColumn < 0 || neighbourColumn >= kGridColumns || neighbourRow < 0
                            || neighbourRow >= kGridRows) {
                        continue;
                    }
                    for (int other = mCellHead[neighbourRow * kGridColumns + neighbourColumn]; other >= 0; other = mNextInCell[other]) {
                        if (other <= ball) {
                            continue; // each pair is handled once
                        }
                        double dx = mX[other] - mX[ball];
                        double dy = mY[other] - mY[ball];
                        double distance = Math.hypot(dx, dy);
                        if (distance >= diameter) {
                            continue;
                        }
                        // Two balls at the same spot: separate them along an arbitrary direction.
                        double normalX = distance > 1e-9 ? dx / distance : 1;
                        double normalY = distance > 1e-9 ? dy / distance : 0;
                        double overlap = diameter - distance;
                        mX[ball] -= normalX * overlap / 2;
                        mY[ball] -= normalY * overlap / 2;
                        mX[other] += normalX * overlap / 2;
                        mY[other] += normalY * overlap / 2;
                        // Equal masses: swap the velocity along the normal (scaled by restitution).
                        double approach = (mVx[other] - mVx[ball]) * normalX + (mVy[other] - mVy[ball]) * normalY;
                        if (approach < 0) {
                            double impulse = -(1 + FuelSimulationConstants.kBallRestitution) * approach / 2;
                            mVx[ball] -= impulse * normalX;
                            mVy[ball] -= impulse * normalY;
                            mVx[other] += impulse * normalX;
                            mVy[other] += impulse * normalY;
                        }
                    }
                }
            }
        }
    }

    /** Balls bounce off the walls and field elements they are lower than, and score in the hub. */
    private void collideWithObstacles() {
        double radius = FuelSimulationConstants.kRadiusMeters;
        for (int ball = 0; ball < mBallCount; ball++) {
            if (!mOnField[ball] || mInRobot[ball]) {
                continue;
            }
            if (isScoringInHub(ball)) {
                mOnField[ball] = false;
                mAirborne[ball] = false;
                mScoredCount++;
                continue;
            }
            for (Box obstacle : mObstacles.getSolids()) {
                // A ball flying above the top of an obstacle passes over it.
                if (mZ[ball] - radius >= obstacle.maxZ()) {
                    continue;
                }
                Translation2d pushOut = FieldObstacles.getCirclePushOut(mX[ball], mY[ball], radius, obstacle);
                if (pushOut != null) {
                    bounce(ball, pushOut, 0, 0, FuelSimulationConstants.kObstacleRestitution);
                }
            }
        }
    }

    /** A falling ball that reaches the top of a hub, inside its opening, has been scored. */
    private boolean isScoringInHub(int ball) {
        if (!mAirborne[ball] || mVz[ball] >= 0) {
            return false;
        }
        double inset = FuelSimulationConstants.kHubOpeningInsetMeters;
        for (Box hub : mObstacles.getHubs()) {
            if (mZ[ball] <= hub.maxZ() + FuelSimulationConstants.kRadiusMeters
                    && mX[ball] > hub.minX() + inset && mX[ball] < hub.maxX() - inset
                    && mY[ball] > hub.minY() + inset && mY[ball] < hub.maxY() - inset) {
                return true;
            }
        }
        return false;
    }

    /** Pushes balls away from the robot's body and picks up the ones the intake reaches. */
    private void collideWithRobot() {
        SwervePhysics chassis = mChassisSupplier.get();
        if (chassis == null) {
            return;
        }
        Pose2d pose = chassis.getPose();
        double cos = pose.getRotation().getCos();
        double sin = pose.getRotation().getSin();
        double halfLength = SwerveSimulationConstants.kCollisionLengthMeters / 2;
        double halfWidth = SwerveSimulationConstants.kCollisionWidthMeters / 2;
        double radius = FuelSimulationConstants.kRadiusMeters;
        // Say on the dashboard why the intake is or is not picking up.
        IntakeState intake = mIntakeSupplier.get();
        String previousIntakeStatus = mIntakeStatus;
        if (!intake.armOut()) {
            mIntakeStatus = "Arm is not out";
        } else if (!intake.rollersPullingIn()) {
            mIntakeStatus = "Rollers are not pulling in";
        } else if (mStorageCount >= FuelSimulationConstants.kStorageCapacity) {
            mIntakeStatus = "Storage is full";
        } else {
            mIntakeStatus = "Picking up";
        }
        if (!mIntakeStatus.equals(previousIntakeStatus)) {
            mNeedsPublish = true;
        }
        boolean intakeActive = mIntakeStatus.equals("Picking up");
        // The intake faces this direction on the robot; its mouth is as wide as that side.
        double intakeCos = Math.cos(FuelSimulationConstants.kIntakeDirectionRadians);
        double intakeSin = Math.sin(FuelSimulationConstants.kIntakeDirectionRadians);
        // Fuel is picked up when it is in front of the intake, between its sides, and has reached the roller,
        // wherever the arm has carried the roller to (it is re-read every loop).
        Translation3d roller = intake.roller();
        double rollerForward = roller.getX() * intakeCos + roller.getY() * intakeSin;
        double rollerSide = -roller.getX() * intakeSin + roller.getY() * intakeCos;
        double intakePickupDepth = rollerForward + radius + FuelSimulationConstants.kIntakePickupReachMeters;
        List<Collider> colliders = mColliderSupplier.get();

        for (int ball = 0; ball < mBallCount; ball++) {
            if (!mOnField[ball] || mInRobot[ball]) {
                continue;
            }
            // Moving parts (turret, intake arm, ...) hit balls on the floor and in the air, except a
            // ball that was only just launched out of one of them.
            if (mLaunchGrace[ball] <= 0) {
                for (Collider collider : colliders) {
                    double middleHeight = (collider.minZ() + collider.maxZ()) / 2;
                    double halfHeight = (collider.maxZ() - collider.minZ()) / 2;
                    if (Math.abs(mZ[ball] - middleHeight) < halfHeight + radius) {
                        collideWithBox(ball, chassis, collider.x(), collider.y(), collider.yawRadians(),
                                collider.halfLength(), collider.halfWidth());
                    }
                }
            }
            // The robot's walls also stop balls that are in the air, up to the top of the walls (a
            // ball that was only just launched out of the turret starts inside the body, so it is skipped).
            if (mAirborne[ball]) {
                if (mLaunchGrace[ball] <= 0
                        && mZ[ball] < SwerveSimulationConstants.kBodyHeightMeters + radius) {
                    collideWithBox(ball, chassis, 0, 0, 0, halfLength, halfWidth);
                }
                continue;
            }
            // The ball's position in the robot's frame (+X forward, +Y left).
            double dx = mX[ball] - pose.getX();
            double dy = mY[ball] - pose.getY();
            double localX = dx * cos + dy * sin;
            double localY = -dx * sin + dy * cos;

            // Intake: in front of the intake, within its width.
            double intakeX = localX * intakeCos + localY * intakeSin;
            double intakeY = -localX * intakeSin + localY * intakeCos;
            boolean alreadyInside = isInsideRobot(localX, localY);
            if (intakeActive && !alreadyInside && intakeX > 0 && intakeX < intakePickupDepth
                    && Math.abs(intakeY - rollerSide) < FuelSimulationConstants.kIntakeHalfWidthMeters) {
                // The roller pulls the ball in: it ends up as a real ball inside the robot.
                pullBallIn(ball, chassis, localY);
                mStorageCount++;
                continue;
            }

            // The body is hollow: only the bumper walls (with the intake opening in front) push balls.
            for (double[] wall : kBodyWalls) {
                collideWithBox(ball, chassis, wall[0], wall[1], 0, wall[2], wall[3]);
            }
        }
    }

    /**
     * Pushes a ball out of a rectangle that is attached to the robot, and bounces it
     * off with the rectangle's own speed taken into account.
     *
     * @param boxX    the rectangle's center in the robot frame (+X forward, +Y left)
     * @param boxY    the rectangle's center in the robot frame
     * @param boxYaw  how far the rectangle is turned relative to the robot (radians)
     * @param halfL   half its length (along its own forward direction)
     * @param halfW   half its width
     */
    private void collideWithBox(int ball, SwervePhysics chassis, double boxX, double boxY, double boxYaw,
            double halfL, double halfW) {
        Pose2d pose = chassis.getPose();
        double robotCos = pose.getRotation().getCos();
        double robotSin = pose.getRotation().getSin();
        // The rectangle's center and heading on the field.
        double centerOffsetX = boxX * robotCos - boxY * robotSin;
        double centerOffsetY = boxX * robotSin + boxY * robotCos;
        double yaw = pose.getRotation().getRadians() + boxYaw;
        double cos = Math.cos(yaw);
        double sin = Math.sin(yaw);
        double radius = FuelSimulationConstants.kRadiusMeters;

        // The ball's position in the rectangle's own frame.
        double dx = mX[ball] - (pose.getX() + centerOffsetX);
        double dy = mY[ball] - (pose.getY() + centerOffsetY);
        double localX = dx * cos + dy * sin;
        double localY = -dx * sin + dy * cos;

        // The point on the rectangle closest to the ball.
        double closestX = Math.max(-halfL, Math.min(localX, halfL));
        double closestY = Math.max(-halfW, Math.min(localY, halfW));
        double offsetX = localX - closestX;
        double offsetY = localY - closestY;
        double distance = Math.hypot(offsetX, offsetY);
        double normalLocalX;
        double normalLocalY;
        double overlap;
        if (distance >= radius) {
            return;
        } else if (distance > 1e-9) {
            normalLocalX = offsetX / distance;
            normalLocalY = offsetY / distance;
            overlap = radius - distance;
        } else {
            // The ball's center is inside the rectangle: leave through the nearest side.
            double front = halfL - localX;
            double back = localX + halfL;
            double left = halfW - localY;
            double right = localY + halfW;
            double nearest = Math.min(Math.min(front, back), Math.min(left, right));
            normalLocalX = nearest == front ? 1 : nearest == back ? -1 : 0;
            normalLocalY = nearest == left ? 1 : nearest == right ? -1 : 0;
            if (normalLocalX != 0) {
                normalLocalY = 0;
            }
            closestX = normalLocalX != 0 ? normalLocalX * halfL : localX;
            closestY = normalLocalY != 0 ? normalLocalY * halfW : localY;
            overlap = nearest + radius;
        }
        // Rotate the contact normal into the field frame, and find how fast the robot is moving at the
        // contact point (its own velocity plus its turning).
        double normalX = normalLocalX * cos - normalLocalY * sin;
        double normalY = normalLocalX * sin + normalLocalY * cos;
        double fromRobotX = centerOffsetX + closestX * cos - closestY * sin;
        double fromRobotY = centerOffsetY + closestX * sin + closestY * cos;
        double surfaceVx = chassis.getFieldVelocityX() - chassis.getAngularVelocityRadiansPerSecond() * fromRobotY;
        double surfaceVy = chassis.getFieldVelocityY() + chassis.getAngularVelocityRadiansPerSecond() * fromRobotX;
        bounce(ball, new Translation2d(normalX * overlap, normalY * overlap), surfaceVx, surfaceVy,
                FuelSimulationConstants.kRobotRestitution);
    }

    /**
     * Moves a ball out of what it hit and bounces it off the surface.
     *
     * @param pushOut     how far to move the ball (its direction is the surface normal)
     * @param surfaceVx   X velocity of the surface (0 for a wall, the robot's speed for the robot)
     * @param surfaceVy   Y velocity of the surface
     * @param restitution 0 = no bounce, 1 = perfect bounce
     */
    private void bounce(int ball, Translation2d pushOut, double surfaceVx, double surfaceVy, double restitution) {
        mX[ball] += pushOut.getX();
        mY[ball] += pushOut.getY();
        double normalX = pushOut.getX() / pushOut.getNorm();
        double normalY = pushOut.getY() / pushOut.getNorm();
        // Only bounce if the ball is moving into the surface, relative to the surface.
        double approach = (mVx[ball] - surfaceVx) * normalX + (mVy[ball] - surfaceVy) * normalY;
        if (approach < 0) {
            mVx[ball] -= (1 + restitution) * approach * normalX;
            mVy[ball] -= (1 + restitution) * approach * normalY;
        }
    }

    private static int getColumn(double x) {
        return Math.max(0, Math.min(kGridColumns - 1, (int) (x / kCellSizeMeters)));
    }

    private static int getRow(double y) {
        return Math.max(0, Math.min(kGridRows - 1, (int) (y / kCellSizeMeters)));
    }

    private static int getCell(double x, double y) {
        return getRow(y) * kGridColumns + getColumn(x);
    }

    /** Publishes the balls still on the field for the 3D field view. */
    private void publish() {
        int onField = 0;
        for (boolean ball : mOnField) {
            if (ball) {
                onField++;
            }
        }
        Pose3d[] poses = new Pose3d[onField];
        int index = 0;
        for (int ball = 0; ball < mBallCount; ball++) {
            if (mOnField[ball]) {
                poses[index++] = new Pose3d(mX[ball], mY[ball], mZ[ball], new Rotation3d());
            }
        }
        Logger.recordOutput(SimulationKeyConstants.kFuelPosesKey, poses);
        Logger.recordOutput(SimulationKeyConstants.kFuelHeldKey, mStorageCount + mNeckCount);
        Logger.recordOutput(SimulationKeyConstants.kFuelInStorageKey, mStorageCount);
        Logger.recordOutput(SimulationKeyConstants.kFuelInNeckKey, mNeckCount);
        // The neck entrance switch sees a ball whenever the neck holds one.
        SmartDashboard.putBoolean(SimulationKeyConstants.kNeckHasBallKey, mNeckCount > 0);
        Logger.recordOutput(SimulationKeyConstants.kFuelScoredKey, mScoredCount);
        Logger.recordOutput(SimulationKeyConstants.kShotStatusKey, mShotStatus);
        Logger.recordOutput(SimulationKeyConstants.kIntakeStatusKey, mIntakeStatus);
    }

    private Supplier<Pose3d> mDisplayPoseSupplier;

    /** The pose the 3D robot is drawn at, so the balls inside it stay with the drawing. */
    /** Called each time a ball is shot, with the fraction of the flywheel's speed the ball takes with it. */
    public void setShotListener(DoubleConsumer shotListener) {
        mShotListener = shotListener;
    }

    public void setDisplayPoseSupplier(Supplier<Pose3d> displayPoseSupplier) {
        mDisplayPoseSupplier = displayPoseSupplier;
    }

    /**
     * The balls in the neck, drawn along the end of the path they travel (FuelSimulationConstants.kBallPath,
     * which ends at the turret). The balls in the storage are real balls on the floor inside the robot, so
     * they are part of the normal fuel poses.
     */
    private Pose3d[] heldPoses() {
        SwervePhysics chassis = mChassisSupplier.get();
        Pose3d robot;
        if (mDisplayPoseSupplier != null) {
            robot = mDisplayPoseSupplier.get();
        } else {
            robot = new Pose3d(chassis == null ? new Pose2d() : chassis.getPose());
        }
        double spacing = FuelSimulationConstants.kBallSpacingMeters;
        double pathLength = getPathLength();
        int slots = (int) (pathLength / spacing);
        int neckBalls = Math.min(mNeckCount, slots);
        Pose3d[] poses = new Pose3d[neckBalls];
        int index = 0;
        for (int i = 0; i < neckBalls; i++) {
            Translation3d at = pointAlongPath(pathLength - (i + 0.5) * spacing);
            poses[index++] = robot.transformBy(new Transform3d(at, new Rotation3d()));
        }
        return poses;
    }

    /** Total length of the ball path in meters. */
    private static double getPathLength() {
        Translation3d[] path = FuelSimulationConstants.kBallPath;
        double length = 0;
        for (int i = 1; i < path.length; i++) {
            length += path[i].getDistance(path[i - 1]);
        }
        return length;
    }

    /** The point this far along the ball path (meters from the intake end), in robot coordinates. */
    private static Translation3d pointAlongPath(double distance) {
        Translation3d[] path = FuelSimulationConstants.kBallPath;
        for (int i = 1; i < path.length; i++) {
            double segment = path[i].getDistance(path[i - 1]);
            if (distance <= segment || i == path.length - 1) {
                double fraction = segment > 0 ? Math.min(1, distance / segment) : 1;
                return path[i - 1].plus(path[i].minus(path[i - 1]).times(fraction));
            }
            distance -= segment;
        }
        return path[path.length - 1];
    }

    /** Puts the robot back to its starting load (called each time the robot is enabled). */
    public void reloadRobot() {
        while (removeOneBallInside()) {
            // Take out every ball that is inside the robot.
        }
        loadBalls(FuelSimulationConstants.kStartingStorageCount, FuelSimulationConstants.kStartingNeckCount);
        mNeedsPublish = true;
    }

    /** True while the neck holds at least one ball (the neck entrance switch reads it). */
    public boolean isBallInNeck() {
        return mNeckCount > 0;
    }

    /* For the standalone checks */

    /** Puts this many balls on the floor inside the robot and this many in the neck. */
    void loadBalls(int storage, int neck) {
        // Start from an empty robot.
        for (int ball = 0; ball < mBallCount; ball++) {
            if (mInRobot[ball]) {
                mOnField[ball] = false;
                mInRobot[ball] = false;
            }
        }
        mNeckCount = neck;
        SwervePhysics chassis = mChassisSupplier.get();
        if (chassis != null) {
            Pose2d pose = chassis.getPose();
            double spacing = FuelSimulationConstants.kBallSpacingMeters;
            int placed = 0;
            for (int ball = 0; ball < mBallCount && placed < storage; ball++) {
                if (mOnField[ball]) {
                    continue;
                }
                // Layers of a 4 by 3 grid of balls on the belts, each layer a little higher than the last.
                int layer = placed / 12;
                int inLayer = placed % 12;
                double x = 0.2 - (inLayer / 4) * spacing;
                double y = ((inLayer % 4) - 1.5) * spacing;
                mX[ball] = pose.getX() + x * pose.getRotation().getCos() - y * pose.getRotation().getSin();
                mY[ball] = pose.getY() + x * pose.getRotation().getSin() + y * pose.getRotation().getCos();
                mZ[ball] = FuelSimulationConstants.kBeltHeightMeters + FuelSimulationConstants.kRadiusMeters
                        + layer * 0.9 * spacing;
                mInRobot[ball] = true;
                mVx[ball] = 0;
                mVy[ball] = 0;
                mVz[ball] = 0;
                mAirborne[ball] = false;
                mOnField[ball] = true;
                placed++;
            }
        }
        mStorageCount = countBallsInside();
    }

    int getHeldCount() {
        return mStorageCount + mNeckCount;
    }

    /** Height of the highest (or lowest) ball inside the robot. */
    double getInsideBallHeight(boolean highest) {
        double result = highest ? -1e9 : 1e9;
        for (int ball = 0; ball < mBallCount; ball++) {
            if (mOnField[ball] && mInRobot[ball]) {
                result = highest ? Math.max(result, mZ[ball]) : Math.min(result, mZ[ball]);
            }
        }
        return result;
    }

    /** How many balls inside the robot have their center inside a box given in the robot frame. */
    int countBallsInRobotFrameBox(double centerX, double centerY, double halfLength, double halfWidth) {
        SwervePhysics chassis = mChassisSupplier.get();
        Pose2d pose = chassis.getPose();
        int count = 0;
        for (int ball = 0; ball < mBallCount; ball++) {
            if (mOnField[ball] && mInRobot[ball]) {
                double dx = mX[ball] - pose.getX();
                double dy = mY[ball] - pose.getY();
                double localX = dx * pose.getRotation().getCos() + dy * pose.getRotation().getSin();
                double localY = -dx * pose.getRotation().getSin() + dy * pose.getRotation().getCos();
                if (Math.abs(localX - centerX) < halfLength && Math.abs(localY - centerY) < halfWidth) {
                    count++;
                }
            }
        }
        return count;
    }

    int getScoredCount() {
        return mScoredCount;
    }

    double getBallX(int ball) {
        return mX[ball];
    }

    double getBallY(int ball) {
        return mY[ball];
    }

    boolean isBallOnField(int ball) {
        return mOnField[ball];
    }

    boolean isAnyBallAirborne() {
        for (int ball = 0; ball < mBallCount; ball++) {
            if (mOnField[ball] && mAirborne[ball]) {
                return true;
            }
        }
        return false;
    }
}
