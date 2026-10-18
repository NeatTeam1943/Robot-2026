// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.Simulation;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.SimulationConstants.FieldSimulationConstants;

/**
 * The solid things on the field (walls, hub, depot, tower uprights, outpost,
 * trench dividers) and the bumps, all as axis-aligned boxes in field meters.
 *
 * <p>
 * Solids stop the robot and the fuel. Each has a height, so a ball flying
 * above one passes over it. Bumps are ramps: the robot climbs them (see
 * {@link #getBumpHeight} and {@link #getBumpSlope}).
 *
 * <p>
 * Positions come from {@link FieldConstants}. The field is symmetric by a
 * half turn, so every blue-side object is mirrored to the red side.
 */
public final class FieldObstacles {

    /** An axis-aligned box. {@code maxZ} is its height above the floor. */
    public record Box(double minX, double minY, double maxX, double maxY, double maxZ) {

        /** A box of unlimited height. */
        public Box(double minX, double minY, double maxX, double maxY) {
            this(minX, minY, maxX, maxY, Double.POSITIVE_INFINITY);
        }

        public static Box centered(double centerX, double centerY, double halfX, double halfY, double height) {
            return new Box(centerX - halfX, centerY - halfY, centerX + halfX, centerY + halfY, height);
        }

        public double centerX() {
            return (minX + maxX) / 2;
        }

        public double centerY() {
            return (minY + maxY) / 2;
        }

        public boolean contains(double x, double y) {
            return x >= minX && x <= maxX && y >= minY && y <= maxY;
        }

        /** The same object on the other alliance's half of the field. */
        public Box mirrored() {
            return new Box(FieldConstants.kLengthMeters - maxX, FieldConstants.kWidthMeters - maxY,
                    FieldConstants.kLengthMeters - minX, FieldConstants.kWidthMeters - minY, maxZ);
        }
    }

    private final List<Box> mSolids;
    private final List<Box> mBumps;
    private final List<Box> mHubs;

    public FieldObstacles(List<Box> solids, List<Box> bumps) {
        this(solids, bumps, List.of());
    }

    /** @param hubs the hub boxes, which also count fuel dropped into them from above */
    public FieldObstacles(List<Box> solids, List<Box> bumps, List<Box> hubs) {
        mSolids = solids;
        mBumps = bumps;
        mHubs = hubs;
    }

    /** Builds this season's field. */
    public static FieldObstacles createField() {
        double length = FieldConstants.kLengthMeters;
        double width = FieldConstants.kWidthMeters;
        double wall = FieldSimulationConstants.kWallThicknessMeters;
        double wallHeight = FieldSimulationConstants.kWallHeightMeters;

        List<Box> solids = new ArrayList<>();
        // Field walls: thick boxes just outside the field so nothing can leave it.
        solids.add(new Box(-wall, -wall, 0, width + wall, wallHeight));
        solids.add(new Box(length, -wall, length + wall, width + wall, wallHeight));
        solids.add(new Box(-wall, -wall, length + wall, 0, wallHeight));
        solids.add(new Box(-wall, width, length + wall, width + wall, wallHeight));

        // Blue-side objects, each mirrored to the red side below.
        Box hub = Box.centered(FieldConstants.kHubMiddle.getX(), FieldConstants.kHubMiddle.getY(),
                FieldConstants.kHubSideLengthMeters / 2, FieldConstants.kHubSideLengthMeters / 2,
                FieldSimulationConstants.kHubHeightMeters);
        List<Box> blueSolids = new ArrayList<>();
        blueSolids.add(hub);
        blueSolids.add(Box.centered(FieldConstants.kDepotMiddle.getX(), FieldConstants.kDepotMiddle.getY(),
                FieldConstants.kDepotXAxisLengthMeters / 2, FieldConstants.kDepotYAxisLengthMeters / 2,
                FieldSimulationConstants.kLowStructureHeightMeters));
        blueSolids.add(Box.centered(FieldConstants.kOutpostMiddle.getX(), FieldConstants.kOutpostMiddle.getY(),
                FieldSimulationConstants.kOutpostHalfDepthMeters, FieldSimulationConstants.kOutpostHalfWidthMeters,
                FieldSimulationConstants.kOutpostHeightMeters));
        // The tower: only the two uprights are solid. The robot can drive in between them,
        // under the bars.
        double uprightOffset = FieldSimulationConstants.kTowerClearWidthMeters / 2
                + FieldSimulationConstants.kTowerUprightHalfWidthMeters;
        for (double side : new double[] { -1, 1 }) {
            blueSolids.add(Box.centered(FieldConstants.kTowerMiddle.getX(),
                    FieldConstants.kTowerMiddle.getY() + side * uprightOffset,
                    FieldSimulationConstants.kTowerHalfDepthMeters,
                    FieldSimulationConstants.kTowerUprightHalfWidthMeters,
                    FieldSimulationConstants.kTowerHeightMeters));
        }
        // The dividers between each trench and its neighbouring bump.
        blueSolids.add(Box.centered(FieldConstants.kHubMiddle.getX(), FieldSimulationConstants.kLowerDividerY,
                FieldSimulationConstants.kBumpDepthMeters / 2, FieldSimulationConstants.kDividerHalfWidthMeters,
                FieldSimulationConstants.kLowStructureHeightMeters));
        blueSolids.add(Box.centered(FieldConstants.kHubMiddle.getX(), FieldSimulationConstants.kUpperDividerY,
                FieldSimulationConstants.kBumpDepthMeters / 2, FieldSimulationConstants.kDividerHalfWidthMeters,
                FieldSimulationConstants.kLowStructureHeightMeters));

        List<Box> bumps = new ArrayList<>();
        for (Translation2d bump : new Translation2d[] { FieldConstants.kDepotBumpMiddle,
                FieldConstants.kOutpostBumpMiddle }) {
            Box box = Box.centered(bump.getX(), bump.getY(), FieldSimulationConstants.kBumpDepthMeters / 2,
                    FieldSimulationConstants.kBumpWidthMeters / 2, FieldSimulationConstants.kBumpHeightMeters);
            bumps.add(box);
            bumps.add(box.mirrored());
        }
        for (Box box : blueSolids) {
            solids.add(box);
            solids.add(box.mirrored());
        }
        return new FieldObstacles(solids, bumps, List.of(hub, hub.mirrored()));
    }

    public List<Box> getSolids() {
        return mSolids;
    }

    public List<Box> getHubs() {
        return mHubs;
    }

    /** Height of the floor at this point: 0 on the carpet, up to the crest on a bump. */
    public double getBumpHeight(double x, double y) {
        for (Box bump : mBumps) {
            if (bump.contains(x, y)) {
                double halfDepth = (bump.maxX() - bump.minX()) / 2;
                return bump.maxZ() * (1 - Math.abs(x - bump.centerX()) / halfDepth);
            }
        }
        return 0;
    }

    /** How steeply the floor rises along the field's X axis at this point (height per meter, 0 off a bump). */
    public double getBumpSlope(double x, double y) {
        for (Box bump : mBumps) {
            if (bump.contains(x, y)) {
                double halfDepth = (bump.maxX() - bump.minX()) / 2;
                return Math.signum(bump.centerX() - x) * bump.maxZ() / halfDepth;
            }
        }
        return 0;
    }

    /**
     * Which way the ramp under the given point slopes along the field's X axis.
     *
     * @return +1 on the uphill half of a bump (height grows with X), -1 on the
     *         downhill half, 0 when not on a bump
     */
    public double getBumpSlopeSign(double x, double y) {
        return Math.signum(getBumpSlope(x, y));
    }

    /**
     * How far to move a rotated rectangle (the robot) so it no longer overlaps a
     * box, using the separating axis test.
     *
     * @return the smallest movement that separates them, or null if they don't
     *         overlap
     */
    public static Translation2d getRectanglePushOut(double x, double y, double yaw, double halfLength,
            double halfWidth, Box box) {
        double cos = Math.cos(yaw);
        double sin = Math.sin(yaw);
        double boxHalfX = (box.maxX() - box.minX()) / 2;
        double boxHalfY = (box.maxY() - box.minY()) / 2;
        double toBoxX = box.centerX() - x;
        double toBoxY = box.centerY() - y;

        // Axis 1: field X. The robot's extent is its half-length and half-width projected on X.
        double robotExtentX = halfLength * Math.abs(cos) + halfWidth * Math.abs(sin);
        double overlapX = robotExtentX + boxHalfX - Math.abs(toBoxX);
        // Axis 2: field Y.
        double robotExtentY = halfLength * Math.abs(sin) + halfWidth * Math.abs(cos);
        double overlapY = robotExtentY + boxHalfY - Math.abs(toBoxY);
        // Axis 3: the robot's forward direction.
        double forwardBoxExtent = boxHalfX * Math.abs(cos) + boxHalfY * Math.abs(sin);
        double forwardDistance = toBoxX * cos + toBoxY * sin;
        double overlapForward = halfLength + forwardBoxExtent - Math.abs(forwardDistance);
        // Axis 4: the robot's left direction.
        double leftBoxExtent = boxHalfX * Math.abs(sin) + boxHalfY * Math.abs(cos);
        double leftDistance = -toBoxX * sin + toBoxY * cos;
        double overlapLeft = halfWidth + leftBoxExtent - Math.abs(leftDistance);

        // A gap on any axis means no collision.
        if (overlapX <= 0 || overlapY <= 0 || overlapForward <= 0 || overlapLeft <= 0) {
            return null;
        }

        // Push out along the axis with the smallest overlap, away from the box.
        double smallest = Math.min(Math.min(overlapX, overlapY), Math.min(overlapForward, overlapLeft));
        if (smallest == overlapX) {
            return new Translation2d(awayFrom(toBoxX) * overlapX, 0);
        }
        if (smallest == overlapY) {
            return new Translation2d(0, awayFrom(toBoxY) * overlapY);
        }
        if (smallest == overlapForward) {
            double push = awayFrom(forwardDistance) * overlapForward;
            return new Translation2d(push * cos, push * sin);
        }
        double push = awayFrom(leftDistance) * overlapLeft;
        return new Translation2d(-push * sin, push * cos);
    }

    /**
     * How far to move a circle (a fuel ball) so it no longer overlaps a box.
     *
     * @return the movement, or null if they don't overlap
     */
    public static Translation2d getCirclePushOut(double x, double y, double radius, Box box) {
        double closestX = Math.max(box.minX(), Math.min(x, box.maxX()));
        double closestY = Math.max(box.minY(), Math.min(y, box.maxY()));
        double dx = x - closestX;
        double dy = y - closestY;
        double distance = Math.hypot(dx, dy);
        if (distance >= radius) {
            return null;
        }
        if (distance > 1e-9) {
            // Center is outside the box: push straight away from the closest point.
            return new Translation2d(dx / distance * (radius - distance), dy / distance * (radius - distance));
        }
        // Center is inside the box: leave through the nearest face.
        double left = x - box.minX();
        double right = box.maxX() - x;
        double bottom = y - box.minY();
        double top = box.maxY() - y;
        double nearest = Math.min(Math.min(left, right), Math.min(bottom, top));
        if (nearest == left) {
            return new Translation2d(-(left + radius), 0);
        }
        if (nearest == right) {
            return new Translation2d(right + radius, 0);
        }
        if (nearest == bottom) {
            return new Translation2d(0, -(bottom + radius));
        }
        return new Translation2d(0, top + radius);
    }

    /** -1 to move away from something that is at a positive offset, +1 otherwise (including dead center). */
    private static double awayFrom(double offset) {
        return offset > 0 ? -1 : 1;
    }
}
