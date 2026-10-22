// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.Simulation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.List;

import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.Constants.SimulationConstants.SwerveSimulationConstants;
import frc.robot.Subsystems.Swerve.SwervePhysics;
import frc.robot.Utils.Simulation.FieldObstacles.Box;

/**
 * Standalone deterministic checks, runnable with gradlew simulationPhysicsCheck.
 *
 * <p>
 * They exercise the physics models directly (no HAL or hardware needed) and
 * throw an AssertionError on the first failure.
 */
public final class SimulationPhysicsChecks {

    /* Test robot (roughly this robot's size and weight) */
    private static final double kHalfSideMeters = 21.73 * 0.0254 / 2;
    private static final double kWheelRadiusMeters = 0.0508;
    private static final double kDriveGearRatio = 6.75;
    private static final double kMassKg = 45;
    private static final double kMomentOfInertia = kMassKg * (0.69 * 0.69 + 0.69 * 0.69) / 12;
    private static final double kWheelFriction = 1.2;
    private static final double kCurrentLimitAmps = 24;

    /* Each check runs 20 physics steps of 1 ms per "tick" (one 20 ms robot loop) */
    private static final int kStepsPerTick = 20;
    private static final double kStepSeconds = 0.001;

    private static void check(boolean condition, String message) {
        if (!condition) {
            throw new AssertionError(message);
        }
    }

    /** Runs the drivetrain with the same voltage on every wheel for the given number of ticks. */
    private static SwervePhysics run(double voltage, double[] angles, int ticks) {
        SwervePhysics sim = new SwervePhysics(DCMotor.getFalcon500(1),
                new Translation2d[] {
                        new Translation2d(kHalfSideMeters, kHalfSideMeters),
                        new Translation2d(kHalfSideMeters, -kHalfSideMeters),
                        new Translation2d(-kHalfSideMeters, kHalfSideMeters),
                        new Translation2d(-kHalfSideMeters, -kHalfSideMeters) },
                kWheelRadiusMeters, kDriveGearRatio, kMassKg, kMomentOfInertia, kWheelFriction,
                kCurrentLimitAmps);
        double[] volts = { voltage, voltage, voltage, voltage };
        for (int i = 0; i < ticks * kStepsPerTick; i++) {
            sim.update(volts, angles, kStepSeconds);
        }
        return sim;
    }

    /** Drives a robot from the left side straight into the fuel in the middle of the field. */
    private static FuelSimulation driveIntoFuel(boolean intakeOn) {
        SwervePhysics robot = run(0, new double[4], 0);
        robot.resetPose(new Pose2d(6, 4.03, new Rotation2d()));
        FuelSimulation fuel = new FuelSimulation(() -> robot, () -> new FuelSimulation.IntakeState(intakeOn, intakeOn, new Translation3d(0.59, 0, 0.1)), () -> null,
                () -> List.of(new FuelSimulation.Collider(0.426, -0.009, 0.166, 0.314, 0, -0.014, 0.33)),
                new FieldObstacles(List.of(
                new Box(-1, -1, 0, 9), new Box(16.54, -1, 17.54, 9), new Box(-1, -1, 17.54, 0),
                new Box(-1, 8.07, 17.54, 9)), List.of()));
        double[] volts = { 6, 6, 6, 6 };
        for (int tick = 0; tick < 150; tick++) {
            for (int step = 0; step < kStepsPerTick; step++) {
                robot.update(volts, new double[4], kStepSeconds);
            }
            fuel.updatePhysics();
        }
        return fuel;
    }

    public static void main(String[] args) {
        /* Drivetrain */

        // No voltage: the robot must stay put.
        SwervePhysics idle = run(0, new double[4], 100);
        check(idle.getPose().getTranslation().getNorm() < 1e-9, "Idle robot moved");

        // Wheels pointing forward: drives straight ahead without drifting or turning.
        SwervePhysics forward = run(6, new double[4], 200);
        check(forward.getPose().getX() > 2, "No forward motion");
        check(Math.abs(forward.getPose().getY()) < 1e-7, "Forward drifted sideways");
        check(Math.abs(forward.getYawRadians()) < 1e-7, "Forward drive rotated");
        check(forward.getSpeedMetersPerSecond() > 0.5 && forward.getSpeedMetersPerSecond() < 7,
                "Forward speed is not physically bounded");

        // Negative voltage: drives backwards.
        SwervePhysics reverse = run(-6, new double[4], 200);
        check(reverse.getPose().getX() < -2, "No reverse motion");

        // Wheels pointing left: strafes without moving forward.
        SwervePhysics strafe = run(6, new double[] { Math.PI / 2, Math.PI / 2, Math.PI / 2, Math.PI / 2 }, 200);
        check(strafe.getPose().getY() > 2 && Math.abs(strafe.getPose().getX()) < 1e-7,
                "Strafe did not follow module direction");

        // Wheels tangent to the robot's center: spins counter-clockwise in place.
        double[] tangent = { 3 * Math.PI / 4, Math.PI / 4, -3 * Math.PI / 4, -Math.PI / 4 };
        SwervePhysics spin = run(3, tangent, 100);
        check(spin.getYawRadians() > 0.5, "Tangential modules did not rotate CCW");
        check(spin.getPose().getTranslation().getNorm() < 0.01, "Spin translated");

        // After a single tick at full voltage the robot must still be accelerating, not at speed.
        SwervePhysics acceleration = run(12, new double[4], 1);
        check(acceleration.getSpeedMetersPerSecond() < 1, "Velocity jumped instantly to setpoint");

        // Cutting power: the robot slows down.
        double starting = forward.getSpeedMetersPerSecond();
        for (int i = 0; i < 2000; i++) {
            forward.update(new double[4], new double[4], kStepSeconds);
        }
        check(forward.getSpeedMetersPerSecond() < starting / 4, "Unpowered drivetrain failed to slow");

        // Pose reset: teleports the robot and clears its velocity.
        forward.resetPose(new Pose2d(2, 3, Rotation2d.fromDegrees(90)));
        check(Math.abs(forward.getPose().getX() - 2) < 1e-9 && Math.abs(forward.getPose().getY() - 3) < 1e-9,
                "Reset pose failed");
        check(forward.getSpeedMetersPerSecond() == 0, "Reset kept chassis velocity");

        // Facing 90 degrees, "forward" must move the robot along +Y on the field.
        for (int i = 0; i < 1000; i++) {
            forward.update(new double[] { 6, 6, 6, 6 }, new double[4], kStepSeconds);
        }
        check(forward.getPose().getY() > 3.1 && Math.abs(forward.getPose().getX() - 2) < 1e-7,
                "Heading did not transform robot-relative motion to field frame");

        // Walls: a solid box from x = 3 m to 4 m.
        FieldObstacles wall = new FieldObstacles(List.of(new Box(3, -10, 4, 20)), List.of());
        SwervePhysics blocked = run(0, new double[4], 0);
        blocked.setObstacles(wall);
        blocked.resetPose(new Pose2d(1, 5, new Rotation2d()));
        for (int i = 0; i < 10000; i++) {
            blocked.update(new double[] { 6, 6, 6, 6 }, new double[4], kStepSeconds);
        }
        // The robot's front face (half a robot length ahead of its center) stops at the wall.
        double stopX = 3 - SwerveSimulationConstants.kCollisionLengthMeters / 2;
        check(Math.abs(blocked.getPose().getX() - stopX) < 0.01, "Robot did not stop at the wall");
        check(blocked.getSpeedMetersPerSecond() < 1e-6, "Robot kept moving into the wall");
        // Diagonal into the wall: stops in X but slides along it in Y.
        blocked.resetPose(new Pose2d(1, 5, new Rotation2d()));
        double diagonal = Math.PI / 4;
        for (int i = 0; i < 10000; i++) {
            blocked.update(new double[] { 6, 6, 6, 6 }, new double[] { diagonal, diagonal, diagonal, diagonal },
                    kStepSeconds);
        }
        check(blocked.getPose().getX() < stopX + 0.01 && blocked.getPose().getY() > 6,
                "Robot did not slide along the wall");
        // Starting inside the wall: pushed out instead of stuck.
        blocked.resetPose(new Pose2d(3.5, 5, new Rotation2d()));
        blocked.update(new double[4], new double[4], kStepSeconds);
        check(blocked.getPose().getX() < 3 || blocked.getPose().getX() > 4, "Robot stayed inside the wall");

        // Bumps: on the uphill half an unpowered robot rolls back down.
        FieldObstacles bump = new FieldObstacles(List.of(), List.of(new Box(3, 0, 4.12, 10)));
        SwervePhysics ramp = run(0, new double[4], 0);
        ramp.setObstacles(bump);
        ramp.resetPose(new Pose2d(3.2, 5, new Rotation2d()));
        for (int i = 0; i < 200; i++) {
            ramp.update(new double[4], new double[4], kStepSeconds);
        }
        check(ramp.getPose().getX() < 3.2, "Robot did not roll back down the bump");

        // Fuel: the robot drives into the block of balls in the middle of the field.
        // Without the intake it pushes them ahead of it and never overlaps one.
        FuelSimulation pushed = driveIntoFuel(false);
        check(pushed.getHeldCount() == FuelSimulationConstants.kStartingHeldCount, "Fuel was picked up with the intake off");
        // Row 15 is in line with the robot; its first ball starts at x = 7.39 m.
        check(pushed.getBallX(15 * 12) > 7.39 + 0.05, "Fuel was not pushed by the robot");
        // With the intake running it collects balls.
        FuelSimulation collected = driveIntoFuel(true);
        check(collected.getHeldCount() > FuelSimulationConstants.kStartingHeldCount, "Intake did not pick up fuel");

        // Moving parts: a bar 1 m ahead of the robot pushes the fuel before the robot's body reaches it.
        SwervePhysics barRobot = run(0, new double[4], 0);
        barRobot.resetPose(new Pose2d(6, 4.03, new Rotation2d()));
        FuelSimulation withBar = new FuelSimulation(() -> barRobot,
                () -> new FuelSimulation.IntakeState(false, false, new Translation3d(0.59, 0, 0.1)), () -> null,
                () -> List.of(new FuelSimulation.Collider(1.0, 0, 0.05, 1.0, 0, 0, 0.3)),
                new FieldObstacles(List.of(new Box(-1, -1, 0, 9), new Box(16.54, -1, 17.54, 9),
                        new Box(-1, -1, 17.54, 0), new Box(-1, 8.07, 17.54, 9)), List.of()));
        double bodyFront = SwerveSimulationConstants.kCollisionLengthMeters / 2;
        for (int tick = 0; tick < 150 && withBar.getBallX(15 * 12) < 7.39 + 0.05; tick++) {
            for (int step = 0; step < kStepsPerTick; step++) {
                barRobot.update(new double[] { 6, 6, 6, 6 }, new double[4], kStepSeconds);
            }
            withBar.updatePhysics();
        }
        check(withBar.getBallX(15 * 12) > 7.39 + 0.05, "The bar did not push the fuel");
        check(barRobot.getPose().getX() + bodyFront < withBar.getBallX(15 * 12) - 0.3,
                "The robot's body reached the fuel before the bar did");

        // Hollow body: balls on the floor inside the robot stay inside as it accelerates, turns and brakes.
        SwervePhysics carrier = run(0, new double[4], 0);
        carrier.resetPose(new Pose2d(2, 2, new Rotation2d()));
        FuelSimulation carried = new FuelSimulation(() -> carrier,
                () -> new FuelSimulation.IntakeState(false, false, new Translation3d(0.59, 0, 0.1)), () -> null,
                () -> List.of(new FuelSimulation.Collider(0.426, -0.009, 0.166, 0.314, 0, -0.014, 0.33)),
                new FieldObstacles(List.of(new Box(-1, -1, 0, 9), new Box(16.54, -1, 17.54, 9),
                        new Box(-1, -1, 17.54, 0), new Box(-1, 8.07, 17.54, 9)), List.of()));
        carried.loadBalls(5, 0);
        check(carried.getHeldCount() == 5, "Balls were not placed inside the robot");
        for (int tick = 0; tick < 100; tick++) {
            double[] volts = tick < 50 ? new double[] { 6, 6, 6, 6 } : new double[] { 0, 0, 0, 0 };
            for (int step = 0; step < kStepsPerTick; step++) {
                carrier.update(volts, new double[4], kStepSeconds);
            }
            carried.updatePhysics();
        }
        check(carried.getHeldCount() == 5, "Balls inside the robot fell out of it");

        // Stacking: 30 balls dropped inside settle on the belts in layers and stay below the wall top plus a ball.
        carried.loadBalls(30, 0);
        for (int tick = 0; tick < 150; tick++) {
            for (int step = 0; step < kStepsPerTick; step++) {
                carrier.update(new double[4], new double[4], kStepSeconds);
            }
            carried.updatePhysics();
        }
        double belt = FuelSimulationConstants.kBeltHeightMeters + FuelSimulationConstants.kRadiusMeters;
        check(carried.getHeldCount() == 30, "Balls were lost or escaped while stacking");
        check(carried.getInsideBallHeight(false) < belt + 0.02, "The lowest ball is not resting on the belts");
        check(carried.getInsideBallHeight(true) > belt + 0.1, "The balls did not stack above the first layer");
        check(carried.getInsideBallHeight(true) < FuelSimulationConstants.kInsideWallTopMeters + 0.3,
                "Balls stacked above the walls instead of being held in");

        // A solid part inside the body (like the turret) cannot be entered, and nothing goes under it.
        SwervePhysics turretRobot = run(0, new double[4], 0);
        turretRobot.resetPose(new Pose2d(2, 2, new Rotation2d()));
        FuelSimulation withTurret = new FuelSimulation(() -> turretRobot,
                () -> new FuelSimulation.IntakeState(false, false, new Translation3d(0.59, 0, 0.1)), () -> null,
                () -> List.of(new FuelSimulation.Collider(-0.1, 0, 0.12, 0.12, 0, 0, 0.551, true)),
                new FieldObstacles(List.of(new Box(-1, -1, 0, 9), new Box(16.54, -1, 17.54, 9),
                        new Box(-1, -1, 17.54, 0), new Box(-1, 8.07, 17.54, 9)), List.of()));
        withTurret.loadBalls(24, 0);
        for (int tick = 0; tick < 200; tick++) {
            for (int step = 0; step < kStepsPerTick; step++) {
                turretRobot.update(new double[4], new double[4], kStepSeconds);
            }
            withTurret.updatePhysics();
        }
        check(withTurret.getHeldCount() == 24, "Balls were lost around the solid part");
        check(withTurret.countBallsInRobotFrameBox(-0.1, 0, 0.12 - 0.01, 0.12 - 0.01) == 0,
                "A ball got inside or under the solid part");

        // Shooting: the robot is 2.5 m from the hub, facing it, with the flywheel at speed while the neck feeds.
        // The ball should leave the robot, fly, and drop into the hub.
        Box hubBox = Box.centered(4.62, 4.03, 0.595, 0.595, 1.83);
        FieldObstacles hubField = new FieldObstacles(List.of(hubBox), List.of(), List.of(hubBox));
        SwervePhysics shooterRobot = run(0, new double[4], 0);
        shooterRobot.resetPose(new Pose2d(4.62 - 2.5, 4.03, new Rotation2d()));
        FuelSimulation shooting = new FuelSimulation(() -> shooterRobot, () -> new FuelSimulation.IntakeState(false, false, new Translation3d(0.59, 0, 0.1)),
                () -> new FuelSimulation.ShooterState(62, 0, new Translation3d(0, 0, 0.5), true, false), () -> List.of(), hubField);
        double[] dragTaken = { 0 };
        shooting.setShotListener(fraction -> dragTaken[0] += fraction);
        shooting.loadBalls(5, 3);
        int heldAtStart = shooting.getHeldCount();
        shooting.updatePhysics();
        check(shooting.getHeldCount() == heldAtStart - 1, "Feeding the shooter did not launch a ball");
        check(shooting.isAnyBallAirborne(), "The launched ball is not flying");
        check(dragTaken[0] > 0, "Shooting a ball did not slow the flywheel");
        for (int tick = 0; tick < 150; tick++) {
            shooting.updatePhysics();
        }
        check(shooting.getScoredCount() > 0, "Shots at the hub from 2.5 m never scored");
        // A flywheel that is not spinning launches nothing.
        FuelSimulation idleShooter = new FuelSimulation(() -> shooterRobot, () -> new FuelSimulation.IntakeState(false, false, new Translation3d(0.59, 0, 0.1)),
                () -> new FuelSimulation.ShooterState(0, 0, new Translation3d(0, 0, 0.5), true, false), () -> List.of(), hubField);
        idleShooter.loadBalls(5, 3);
        idleShooter.updatePhysics();
        check(idleShooter.getHeldCount() == heldAtStart, "A stopped flywheel launched a ball");

        // Tower: only the uprights are solid, so a robot can drive between them.
        FieldObstacles tower = new FieldObstacles(List.of(Box.centered(1, 3.15, 0.5, 0.05, 2),
                Box.centered(1, 4.35, 0.5, 0.05, 2)), List.of());
        SwervePhysics underBar = run(0, new double[4], 0);
        underBar.setObstacles(tower);
        underBar.resetPose(new Pose2d(-1, 3.75, new Rotation2d()));
        for (int i = 0; i < 5000; i++) {
            underBar.update(new double[] { 6, 6, 6, 6 }, new double[4], kStepSeconds);
        }
        check(underBar.getPose().getX() > 2, "Robot could not drive between the tower uprights");

        // Bump height: the chassis is lifted while on a bump and tilted nose up going up.
        FieldObstacles hill = new FieldObstacles(List.of(), List.of(new Box(3, 0, 4.12, 10, 0.165)));
        SwervePhysics climbing = run(0, new double[4], 0);
        climbing.setObstacles(hill);
        climbing.resetPose(new Pose2d(3.3, 5, new Rotation2d()));
        check(climbing.getHeightMeters() > 0.05, "Chassis was not lifted on the bump");
        check(climbing.getPitchRadians() < -0.1, "Chassis did not tilt nose up on the uphill side");

        System.out.println("PASS: idle, forward, reverse, strafe, spin, acceleration, braking, pose reset,");
        System.out.println("      field frame transform, walls, bumps, tower, fuel, and shooting");
    }
}
