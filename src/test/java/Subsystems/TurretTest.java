package Subsystems;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotMap;
import frc.robot.Commands.TurretCommands.Rotate;
import frc.robot.Subsystems.Turret;

public class TurretTest {

    private Turret mTurret;
    private DIOSim mResetSwitchSim;

    @BeforeEach
    public void setup() {
        mTurret = new Turret();
        mResetSwitchSim = new DIOSim(RobotMap.TurretMap.kResetSwitchPort);
        mResetSwitchSim.setValue(false);
    }

    @AfterEach
    public void shutdown() {
        mTurret.close();
    }

    @ParameterizedTest
    @CsvSource({
            "0, 0",
            "90, 90",
            "-50, 0",
            "140, 90",
            "30, 30",
            "45, 45"
    })
    public void testConvertToValidAngleWorks(double input, double expected) {
        assert Turret.convertToValidAngle(input) == expected;
    }

    /* allows you to just input the target x,y and the current x,y */
    @ParameterizedTest
    @CsvSource({
            "5, 5, 0, 0",
            "10, 0, 0, 0",
            "0, 10, 0, 0",
            "5, 5, 5, 5",
            "10, 10, 5, 5",
            "-5, -5, 0, 0"
    })
    public void testGetFieldRelativeTargetAngle(double targetX, double targetY, double currentX, double currentY) {
        Translation2d targetPose = new Translation2d(targetX, targetY);
        Pose2d currentPose = new Pose2d(currentX, currentY, new Rotation2d(0));
        assert Rotate.getFieldRelativeTargetAngle(targetPose, currentPose) == Math
                .toDegrees(Math.atan2(targetY - currentY, targetX - currentX));
    }

    // * this needs the angle calculated.*/
    @ParameterizedTest
    @CsvSource({
            "0, 0, 0",
            "1, 1, 45",
            "1, -1, -45",
            "-1, 1, 135",
            "-1, -1, -135"
    })
    public void testGetFieldRelativeTargetAngleWithKnownValues(double x, double y,
            double expectedAngle) {
        Translation2d targetPose = new Translation2d(x, y);
        Pose2d currentPose = new Pose2d(0, 0, new Rotation2d(0));
        assert Rotate.getFieldRelativeTargetAngle(targetPose, currentPose) == expectedAngle;
    }

    @ParameterizedTest
    @CsvSource({
            "0, 0, 0",
            "90, 90, 0",
            "-50, 0, -50",
            "140, 90, 50",
            "30, 20, 10",
            "45, 30, 15",
    })
    public void testRobotRelativeTargetAngle(double fieldRelativeTargetAngle, double gyroAngle, double expectOutput) {
        assert Rotate.getRobotRelativeTargetAngle(fieldRelativeTargetAngle, gyroAngle) == expectOutput;
    }

    @Test
    public void testZeroTurret() {
        assert !mTurret.isAtBase();
        fakeBaseReached();
        assert mTurret.isAtBase();
    }

    public void fakeBaseReached() {
        mResetSwitchSim.setValue(true);
    }
}