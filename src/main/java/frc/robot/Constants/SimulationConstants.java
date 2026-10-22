// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Constants;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;

import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.TimedRobot;

/**
 * Simulation estimates only. Replace inertias, tire stiffness and pivots with
 * measurements.
 */
public final class SimulationConstants {
    private SimulationConstants() {
    }

    /**
     * Simulator only: one gamepad (the driver's, port 0) drives and runs the
     * mechanisms. The driver's A
     * (zero heading) and B (auto aim) are left off so the mechanism buttons keep
     * them, and the turret turns
     * with the right stick Y. Set to false to use two controllers again.
     */
    public static final boolean kSingleController = false;

    /* Timing: each 20 ms robot loop is split into small physics steps */
    public static final double kLoopPeriodSeconds = TimedRobot.kDefaultPeriod;
    public static final int kSubstepCount = 20;
    public static final double kSubstepPeriodSeconds = kLoopPeriodSeconds / kSubstepCount;

    /* Battery */
    /** Battery voltage used to convert motor power into battery current. */
    public static final double kNominalVoltage = 12.0;
    /** Floor for the simulated battery so heavy loads don't cause a brownout. */
    public static final double kMinimumBatteryVoltage = 6.0;

    /* Pass these to a mechanism that has no hard stops */
    public static final double kUnboundedMinimum = Double.NEGATIVE_INFINITY;
    public static final double kUnboundedMaximum = Double.POSITIVE_INFINITY;

    public static final class SwerveSimulationConstants {
        // Match the wheel dimensions and reduction used by the real module/odometry.
        public static final double kWheelRadiusMeters = SwerveConstants.kWheelCircumference / (2 * Math.PI);
        public static final double kMassKg = SwerveConstants.kRobotMassKg;
        // Rectangle formula: m * (length^2 + width^2) / 12.
        // The original PathPlanner MOI uses integer division (1 / 12 == 0).
        public static final double kMomentOfInertiaKgMetersSquared = kMassKg
                * (Math.pow(SwerveConstants.kRobotLength, 2) + Math.pow(SwerveConstants.kRobotWidth, 2)) / 12.0;
        /** Tire force per m/s of slip, in N per (m/s). Higher means grippier. */
        public static final double kTireStiffness = 180.0;
        public static final double kWheelInertia = 0.025; // kg*m^2
        public static final double kSteeringInertia = 0.04; // kg*m^2
        public static final double kSteeringCurrentLimitAmps = 40.0;
        /** Fraction of motor torque that reaches the wheel (gearbox losses). */
        public static final double kDriveEfficiency = 0.90;
        /** Size of the robot (with bumpers) for hitting walls and field elements. */
        public static final double kBumperThicknessMeters = 0.09; // estimate, on each side
        public static final double kCollisionLengthMeters = SwerveConstants.kRobotLength + 2 * kBumperThicknessMeters;
        public static final double kCollisionWidthMeters = SwerveConstants.kRobotWidth + 2 * kBumperThicknessMeters;
        /**
         * How tall the robot's walls are (from CAD): balls in the air below this height
         * hit the body.
         */
        public static final double kBodyHeightMeters = 0.55;
    }

    public static final class ShooterSimulationConstants {
        /**
         * The fraction of the flywheel's speed each ball takes with it when it is shot
         * (it then speeds up again).
         */
        public static final double kBallDragFraction = 0.1;
        public static final double kInertia = 0.008; // kg*m^2
        public static final double kCurrentLimitAmps = 80.0;
        /** Master and follower together act as one stronger motor. */
        public static final int kMotorCount = 2;
    }

    /**
     * The roller on the end of the intake arm (model_3 in the AdvantageScope
     * config).
     */
    public static final class IntakeRollerSimulationConstants {
        /**
         * The roller's zeroedPosition in the AdvantageScope config.json (meters, robot
         * frame).
         */
        public static final Translation3d kZeroedPosition = new Translation3d(0, 0, 0);
        /**
         * The point the roller's axle goes through, with the arm folded (meters, robot
         * frame). Read from
         * the middle of model_3's geometry, so tune it if the roller wobbles.
         */
        public static final Translation3d kPivot = new Translation3d(0.554, -0.009, 0.116);
    }

    public static final class RollerSimulationConstants {
        // Shared by the intake rollers, storage and neck transporters.
        public static final double kInertia = 0.002; // kg*m^2
        public static final double kCurrentLimitAmps = 40.0;
        public static final double kGearRatio = 1.0;
    }

    public static final class TurretSimulationConstants {
        public static final double kInertia = 0.40; // kg*m^2
        public static final double kGearRatio = 120.0;
        public static final double kCurrentLimitAmps = 40.0;
        // Hard stops: 0 is home, the turret can travel a quarter turn.
        public static final double kMinimumAngleRadians = 0.0;
        public static final double kMaximumAngleRadians = Math.PI / 2;
        /** The reset switch reads "at base" within this angle of home. */
        public static final double kHomeToleranceRadians = Math.PI / 180;
        /**
         * The turret's zeroedPosition in the AdvantageScope config.json (meters, robot
         * frame).
         */
        public static final Translation3d kZeroedPosition = new Translation3d(-0.185, -0.19, 0.4);
        /**
         * The point the turret really spins about, and where shots leave the robot.
         * Tune it
         * live with Simulation/Submodels/Turret/PivotX/Y/Z until the turret turns about
         * its own centre, then copy the numbers here.
         */
        public static final Translation3d kPivot = kZeroedPosition.plus(new Translation3d(-0.185, -0.176, 0));
        /**
         * The turret and shooter as a box that balls bounce off (estimates, meters).
         */
        /*
         * The turret model (model_1) is 0.256 m long and 0.319 m wide, centered 0.03 m
         * to the left of its
         * axle, and its top is at 0.551 m (the top of the walls). It is solid all the
         * way down to the floor,
         * so no ball can get under it.
         */
        /**
         * Which way the turret's front (the end the balls leave from) points when the
         * turret is at angle 0,
         * measured counter-clockwise from the robot's front (radians). The model is
         * longest from side to side,
         * and the balls leave toward the robot's right, so this is -90 degrees. Use +PI
         * / 2 for the left.
         */
        public static final double kFrontDirectionRadians = -Math.PI / 2;
        /**
         * The turret model reaches this far in front of its axle (the muzzle end) and
         * 0.191 m behind it.
         */
        public static final double kFrontReachMeters = 0.128;
        public static final double kColliderHalfLength = 0.1595; // front to back
        public static final double kColliderHalfWidth = 0.128; // side to side
        /**
         * The middle of the model is this far in front of the axle (negative: behind
         * it).
         */
        public static final double kColliderCenterForwardMeters = -0.0315;
        public static final double kColliderMinHeight = 0;
        public static final double kColliderMaxHeight = 0.551;
        /**
         * Shots start this far inside the front end of the turret model, so they travel
         * out of it (meters).
         */
        public static final double kShotStartInsideMeters = 0.03;
        /**
         * Height above the floor that shots start at (about the middle of the turret
         * model, meters).
         */
        public static final double kShotHeightMeters = 0.45;
    }

    public static final class IntakeAxisSimulationConstants {
        public static final double kInertia = 0.15; // kg*m^2, gravity is not modeled.
        /**
         * The arm is strong and holds itself up: voltages smaller than this (such as
         * the
         * 0.01 duty stall command that only fights gravity on the robot) do not move
         * it.
         */
        public static final double kHoldVoltage = 0.5;
        public static final double kGearRatio = 30.0;
        public static final double kCurrentLimitAmps = 40.0;
        // Hard stops: 0 is folded in, -165 degrees is fully extended.
        public static final double kMinimumAngleRadians = -165 * Math.PI / 180;
        public static final double kMaximumAngleRadians = 0.0;
        /** The folded magnet switch reads "folded" within this angle of home. */
        public static final double kHomeToleranceRadians = Math.PI / 180;
        /**
         * The intake's zeroedPosition in the AdvantageScope config.json (meters, robot
         * frame).
         */
        public static final Translation3d kZeroedPosition = new Translation3d(0.056, 0, -0.045);
        /**
         * The point the intake arm really swings about (for example the centre of its
         * bolt). Tune it live with Simulation/Submodels/Intake/PivotX/Y/Z until the arm
         * swings about that point, then copy the numbers here.
         */
        public static final Translation3d kPivot = new Translation3d(0.265, 0.0, 0.325);
    }

    public static final class ClimberSimulationConstants {
        // Rotor-equivalent model until lift mass, drum size and gearing are measured.
        public static final double kInertia = 0.02; // kg*m^2
        public static final double kGearRatio = 1.0;
        public static final double kCurrentLimitAmps = 40.0;
        public static final double kMinimumAngleRadians = 0.0;
        public static final double kMaximumAngleRadians = ClimberConstants.kOpenedRotations * 2 * Math.PI;
        /** The limit switch reads "home" within this many rotor rotations of zero. */
        public static final double kHomeToleranceRotations = 0.5;
        /**
         * How far the climber model rises when fully opened (meters); adjust to match
         * the CAD.
         */
        public static final double kTravelMeters = 0.5;
    }

    /**
     * Field element sizes that FieldConstants doesn't have. Estimates: check
     * against the field drawings.
     */
    public static final class FieldSimulationConstants {
        /** Thickness of the invisible walls placed around the field. */
        public static final double kWallThicknessMeters = 1.0;

        /* Heights (meters): a ball flying lower than the top of an obstacle hits it */
        public static final double kWallHeightMeters = 0.5;
        public static final double kHubHeightMeters = 1.83;
        public static final double kLowStructureHeightMeters = 0.5;
        public static final double kTowerHeightMeters = 2.0;
        public static final double kOutpostHeightMeters = 1.0;

        /*
         * Tower: only the two uprights are solid, so a robot can drive in between them
         * (under the bars)
         */
        public static final double kTowerHalfDepthMeters = 0.53;
        public static final double kTowerUprightHalfWidthMeters = 0.05;
        /**
         * Open space between the two uprights; the robot (with bumpers) must fit
         * through it.
         */
        public static final double kTowerClearWidthMeters = 1.1;
        public static final double kOutpostHalfDepthMeters = 0.3;
        public static final double kOutpostHalfWidthMeters = 0.6;

        /* Bumps: ramps the robot drives over, crossing along the field's X axis */
        public static final double kBumpDepthMeters = 1.12; // along X, the driving direction
        public static final double kBumpWidthMeters = 1.854; // along Y
        public static final double kBumpHeightMeters = 0.165; // at the crest, in the middle
        /**
         * Slope of the ramp; gravity along it slows the robot going up and speeds it up
         * going down.
         */
        public static final double kBumpAngleRadians = Math.atan(kBumpHeightMeters / (kBumpDepthMeters / 2));

        /* Dividers between each trench and its bump */
        public static final double kLowerDividerY = 1.43;
        public static final double kUpperDividerY = 8.07 - kLowerDividerY;
        public static final double kDividerHalfWidthMeters = 0.15;
    }

    public static final class FuelSimulationConstants {
        public static final double kRadiusMeters = 0.075; // 5.91 in diameter
        public static final int kSubstepCount = 4;
        public static final double kGravityMetersPerSecondSquared = 9.81;
        /** Balls slow down by this much per second while rolling on the carpet. */
        public static final double kRollingDecelerationMetersPerSecondSquared = 1.2;
        public static final double kBallRestitution = 0.5;
        public static final double kObstacleRestitution = 0.4;
        public static final double kRobotRestitution = 0.3;
        /** Fraction of vertical speed kept when a flying ball hits the floor. */
        public static final double kFloorRestitution = 0.4;

        /* Starting layout: a block of fuel in the middle of the neutral zone */
        public static final int kStartRows = 30;
        public static final int kStartColumns = 12;
        public static final double kStartSpacingMeters = 0.16;
        /**
         * Fuel the robot starts the match holding: some in the storage, some already in
         * the neck.
         */
        public static final int kStartingStorageCount = 0;
        public static final int kStartingNeckCount = 0;
        public static final int kStartingHeldCount = kStartingStorageCount + kStartingNeckCount;
        /** How many balls fit in the neck, ready to shoot. */
        public static final int kNeckCapacity = 3;
        /** Time for the storage transporter to move one ball into the neck. */
        public static final double kTransferPeriodSeconds = 0.15;
        /** A transporter counts as running when its output is beyond this. */
        public static final double kTransportOutputThreshold = 0.05;

        /* Intake: balls inside this area in front of the robot are picked up */
        /*
         * The intake, measured from the robot model (model_2): a frame that sticks out
         * past the front bumper.
         * All distances are in the intake's own direction (kIntakeDirectionRadians),
         * from the robot's center.
         */
        public static final double kIntakeBackMeters = 0.26; // where the intake frame starts
        public static final double kIntakeFrontMeters = 0.592; // where it ends (the roller is at the end)
        public static final double kIntakeCenterSideMeters = -0.009; // sideways offset of its middle
        public static final double kIntakeHalfWidthMeters = 0.314;
        public static final double kIntakeHeightMeters = 0.33;
        public static final double kIntakeBottomMeters = -0.014;
        /**
         * The roller picks up fuel while its axle is lower than this (so it reaches the
         * fuel on the floor).
         */
        public static final double kIntakePickupHeightMeters = 0.2;
        /**
         * Fuel whose center gets this close to the roller (past the intake's front) is
         * picked up.
         */
        public static final double kIntakePickupReachMeters = 0.05;
        /**
         * Which side of the robot the intake is on: 0 = front (+X), PI / 2 = left, PI =
         * back, -PI / 2 = right.
         */
        public static final double kIntakeDirectionRadians = 0;
        /**
         * The path the balls travel inside the robot, from the intake mouth (front of
         * the robot) up through
         * the storage and neck to the turret (robot frame: +X forward, +Y left, +Z up,
         * meters). Read off a
         * top-down picture of the robot, so heights and exact positions are estimates.
         */
        public static final Translation3d[] kBallPath = {
                new Translation3d(0.62, 0.03, 0.15), new Translation3d(0.25, 0.09, 0.25),
                new Translation3d(-0.03, 0.12, 0.35), new Translation3d(-0.17, 0.105, 0.40),
                new Translation3d(-0.27, -0.09, 0.45), new Translation3d(-0.28, -0.29, 0.50)
        };
        /** Gap between balls drawn along the path. */
        public static final double kBallSpacingMeters = 0.17;
        /**
         * The intake arm must be folded out past this angle (radians, negative is out)
         * to pick up.
         */
        public static final double kIntakeExtendedAngleRadians = Math.toRadians(-90);
        /** The most balls the robot may hold inside it. */
        public static final int kStorageCapacity = 40;
        /**
         * The top of the robot's inner walls (meters above the floor). Balls inside
         * stack up to here.
         */
        public static final double kInsideWallTopMeters = 0.55;
        /**
         * The belts the balls sit on are this far below the top of the walls (meters):
         * 0.16824691 m above the floor.
         */
        public static final double kBeltDepthBelowWallTopMeters = 0.38175309;
        public static final double kBeltHeightMeters = kInsideWallTopMeters - kBeltDepthBelowWallTopMeters;
        /**
         * How fast a ball resting on the belts is dragged along with the robot (per
         * second).
         */
        public static final double kBeltDragPerSecond = 4.0;
        /**
         * How much of its speed a ball keeps when it bounces off another ball inside
         * the robot.
         */
        public static final double kInsideBallRestitution = 0.1;
        /**
         * Speed a ball is pulled into the robot at when the roller takes it (meters per
         * second).
         */
        public static final double kPullInSpeedMetersPerSecond = 0.8;
        /**
         * A ball just shot out of the turret ignores the moving parts for this long (it
         * starts inside them).
         */
        public static final double kLaunchGraceSeconds = 0.25;

        /* Shooting */
        /** Launch angle above the floor (the shooter is fixed). */
        public static final double kLaunchAngleRadians = ShooterConstants.RpsClass.shooterAngle;
        public static final double kFlywheelRadiusMeters = ShooterConstants.RpsClass.flywheelRadius;
        /**
         * Ball exit speed as a fraction of the flywheel's surface speed. About 0.44
         * makes the ball reach the hub at the RPS values in ShooterConstants.
         */
        public static final double kExitSpeedRatio = 0.44;
        /** The flywheel must be at least this fast for a ball to be launched. */
        public static final double kMinimumFlywheelRps = 20;
        /** Time between balls while the neck is feeding the shooter. */
        public static final double kFeedPeriodSeconds = 0.12;
        /** The neck drives toward the shooter with a negative output. */
        public static final double kFeedOutputThreshold = -0.05;
        /**
         * A ball dropping into the hub from above is scored when it passes this far
         * inside the hub's edge.
         */
        public static final double kHubOpeningInsetMeters = 0.1;
    }

    /**
     * Drive wheel friction while the motors are in coast (they do nothing to slow
     * the wheels).
     */
    public static final double kCoastWheelFrictionNmPerRadPerSecond = 0.014;
    /** Fraction of speed a coasting mechanism loses per second. */
    public static final double kCoastDampingPerSecond = 0.5;

    /**
     * motor.
     */

    /** Correct the physical configuration for desktop PathPlanner only. */
    public static RobotConfig getPathPlannerConfig() {
        return new RobotConfig(SwerveSimulationConstants.kMassKg,
                SwerveSimulationConstants.kMomentOfInertiaKgMetersSquared,
                new ModuleConfig(SwerveSimulationConstants.kWheelRadiusMeters,
                        SwerveConstants.kMaxAutoVelocity, SwerveConstants.kWheelCOF,
                        SwerveConstants.kDriveGearbox.withReduction(SwerveConstants.kDriveGearRatio),
                        SwerveConstants.kDriveStatorCurrentLimit, 1),
                SwerveConstants.kModuleTranslations);
    }
}
