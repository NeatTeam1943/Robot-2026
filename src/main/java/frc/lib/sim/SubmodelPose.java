// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.sim;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * One call that gives a rotating part of the 3D robot model (a turret, an
 * intake arm, ...) the pose that makes it spin about its real pivot.
 *
 * <pre>
 * // In a subsystem:
 * public Pose3d getSimulationComponentPose() {
 *     return SubmodelPose.rotating("Intake", kZeroedPosition, kPivot, Axis.Y, angleRadians);
 * }
 * </pre>
 *
 * <p>
 * Send it:
 * <ul>
 * <li>the part's name,</li>
 * <li>its {@code zeroedPosition} from the AdvantageScope config.json (the point
 * AdvantageScope spins it about now),</li>
 * <li>its pivot: the point it should really spin about (for example the center of
 * the bolt it turns on), in robot coordinates (meters),</li>
 * <li>the axis it rotates about, and the angle.</li>
 * </ul>
 * Publish the result as that part's entry in the component poses.
 *
 * <h3>Finding the pivot</h3>
 * The pivot can be changed live, without redeploying: change
 * {@code Simulation/Submodels/<name>/PivotX}, {@code PivotY} and {@code PivotZ}
 * on the dashboard. A cross (see below) shows where the pivot currently is, so
 * move it until the cross sits on the point the part should turn about. Then
 * copy those three numbers into the pivot constant.
 *
 * <h3>Seeing what is happening</h3>
 * For every part, these topics are published as Pose3d arrays. Add them in the
 * 3D field as Trajectory objects:
 * <ul>
 * <li>{@code Simulation/Submodels/<name>/SpinPointTarget}: a cross on the
 * pivot you chose. The part turns about it.</li>
 * <li>{@code .../SpinPointNow}: a cross where AdvantageScope spins the part by
 * itself (the zeroedPosition). It moves while the part turns.</li>
 * <li>{@code .../Link}: a line between the two</li>
 * <li>{@code .../Path}: the arc the second cross follows</li>
 * </ul>
 * Turn the lines off with {@code Simulation/SubmodelDebugLines}.
 */
public final class SubmodelPose {

    /**
     * The axis a part rotates about, in robot coordinates (+X forward, +Y left, +Z
     * up).
     */
    public enum Axis {
        X, Y, Z;

        Rotation3d rotation(double angleRadians) {
            return switch (this) {
                case X -> new Rotation3d(angleRadians, 0, 0);
                case Y -> new Rotation3d(0, angleRadians, 0);
                case Z -> new Rotation3d(0, 0, angleRadians);
            };
        }
    }

    private static final String kDebugLinesKey = "Simulation/SubmodelDebugLines";
    private static final String kPrefix = "Simulation/Submodels/";
    private static final double kCrossHalfSizeMeters = 0.05;
    private static final int kPathPoints = 24;

    private static Supplier<Pose2d> sRobotPoseSupplier = Pose2d::new;

    /**
     * Tells the debug lines where the robot is on the field. Call once at startup.
     */
    public static void setRobotPoseSupplier(Supplier<Pose2d> robotPoseSupplier) {
        sRobotPoseSupplier = robotPoseSupplier;
    }

    /**
     * @param name           the part's name, used for its dashboard values and
     *                       topics
     * @param zeroedPosition the part's zeroedPosition in the AdvantageScope config
     *                       (robot coordinates, meters)
     * @param pivot          where the part should spin about. This is the starting
     *                       value; it can be changed live on the dashboard.
     * @param axis           the axis the part rotates about
     * @param angleRadians   how far the part has turned
     * @return the part's pose, to publish as its entry in the component poses
     */
    public static Pose3d rotating(String name, Translation3d zeroedPosition, Translation3d pivot, Axis axis,
            double angleRadians) {
        Translation3d livePivot = getLivePivot(name, pivot);

        // AdvantageScope spins the part about the zeroedPosition. Shifting the part by
        // (offset - rotated offset) makes it spin about the pivot instead.
        Translation3d offset = livePivot.minus(zeroedPosition);
        Rotation3d rotation = axis.rotation(angleRadians);
        publishDebugLines(name, zeroedPosition, offset, axis, angleRadians);
        return new Pose3d(shiftFor(offset, rotation), rotation);
    }

    /**
     * The pivot of a part, as set live on the dashboard
     * (Simulation/Submodels/&lt;name&gt;/PivotX, PivotY, PivotZ). The value passed in is what the
     * dashboard starts with.
     */
    public static Translation3d getLivePivot(String name, Translation3d pivot) {
        String pivotKey = kPrefix + name + "/Pivot";
        SmartDashboard.setDefaultNumber(pivotKey + "X", pivot.getX());
        SmartDashboard.setDefaultNumber(pivotKey + "Y", pivot.getY());
        SmartDashboard.setDefaultNumber(pivotKey + "Z", pivot.getZ());
        return new Translation3d(SmartDashboard.getNumber(pivotKey + "X", pivot.getX()),
                SmartDashboard.getNumber(pivotKey + "Y", pivot.getY()),
                SmartDashboard.getNumber(pivotKey + "Z", pivot.getZ()));
    }

    /**
     * A part that spins on its own axis while another part carries it round, such as an intake roller
     * on the end of a swinging arm.
     *
     * @param name           the part's name (its pivot can be tuned live like any other part)
     * @param zeroedPosition the part's zeroedPosition in the AdvantageScope config
     * @param pivot          the point the part's own axis goes through, in robot coordinates with the
     *                       carrying part at angle 0
     * @param axis           the axis the part spins about
     * @param angleRadians   how far the part has spun
     * @param carrierPivot   the point the carrying part swings about
     * @param carrierAxis    the axis the carrying part swings about
     * @param carrierAngle   how far the carrying part has swung
     */
    public static Pose3d spinningOnCarrier(String name, Translation3d zeroedPosition, Translation3d pivot,
            Axis axis, double angleRadians, Translation3d carrierPivot, Axis carrierAxis, double carrierAngle) {
        Translation3d livePivot = getLivePivot(name, pivot);
        Rotation3d spin = axis.rotation(angleRadians);
        Rotation3d swing = carrierAxis.rotation(carrierAngle);
        Rotation3d rotation = spin.rotateBy(swing);

        // A point p of the part ends up at: carrierPivot + swing * (pivot + spin * (p - pivot) - carrierPivot).
        Translation3d axisPoint = carrierPivot.plus(livePivot.minus(carrierPivot).rotateBy(swing));
        Translation3d shift = axisPoint.minus(livePivot.rotateBy(rotation));
        // In AdvantageScope's form the part is turned about its zeroedPosition and then moved by the pose's
        // translation, so subtract what that turning already does.
        Translation3d translation = shift.minus(zeroedPosition).plus(zeroedPosition.rotateBy(rotation));
        publish(name + "/SpinPointTarget", cross(axisPoint));
        return new Pose3d(translation, rotation);
    }


    /**
     * How far the part must be moved so that it spins about the point one offset
     * from the pivot.
     */
    private static Translation3d shiftFor(Translation3d offset, Rotation3d rotation) {
        return offset.minus(offset.rotateBy(rotation));
    }

    private static void publishDebugLines(String name, Translation3d pivot, Translation3d offset, Axis axis,
            double angleRadians) {
        if (!SmartDashboard.getBoolean(kDebugLinesKey, true)) {
            publish(name + "/SpinPointNow", List.of());
            publish(name + "/SpinPointTarget", List.of());
            publish(name + "/Link", List.of());
            publish(name + "/Path", List.of());
            return;
        }
        // Where the pivot ends up after the pose's shift, and where the part really
        // spins about.
        Translation3d now = pivot.plus(shiftFor(offset, axis.rotation(angleRadians)));
        Translation3d target = pivot.plus(offset);
        publish(name + "/SpinPointNow", cross(now));
        publish(name + "/SpinPointTarget", cross(target));
        publish(name + "/Link", List.of(now, target));

        // The arc "now" follows over a quarter turn in the direction the part is
        // turning.
        double sweep = (angleRadians < 0 ? -1 : 1) * Math.PI / 2;
        List<Translation3d> path = new ArrayList<>();
        for (int i = 0; i <= kPathPoints; i++) {
            path.add(pivot.plus(shiftFor(offset, axis.rotation(sweep * i / kPathPoints))));
        }
        publish(name + "/Path", path);
    }

    /** A small plus sign, so a point shows up as a drawable line. */
    private static List<Translation3d> cross(Translation3d center) {
        double size = kCrossHalfSizeMeters;
        return List.of(center.plus(new Translation3d(-size, 0, 0)), center.plus(new Translation3d(size, 0, 0)),
                center, center.plus(new Translation3d(0, -size, 0)), center.plus(new Translation3d(0, size, 0)));
    }

    /** Converts points in robot coordinates to field poses and publishes them. */
    private static void publish(String topic, List<Translation3d> robotPoints) {
        Pose3d robot = new Pose3d(sRobotPoseSupplier.get());
        Pose3d[] poses = new Pose3d[robotPoints.size()];
        for (int i = 0; i < poses.length; i++) {
            Pose3d point = robot.transformBy(new Transform3d(robotPoints.get(i), new Rotation3d()));
            poses[i] = new Pose3d(point.getTranslation(), new Rotation3d());
        }
        Logger.recordOutput(kPrefix + topic, poses);
    }
}
