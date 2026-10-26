package frc.robot.Subsystems;

import java.util.stream.Stream;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;

import edu.wpi.first.math.geometry.Translation2d;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.SwitchIO;
import frc.robot.RobotMap;
import frc.robot.Commands.TurretCommands.Rotate;

public class TurretTest {

    private StaticTurret mTurret;
    private MotorIOTalonFX mMotor;
    private SwitchIO mResetSwitch;
    private DIOSim mResetSwitchSim;

    @BeforeEach
    public void setup() {
        mMotor = new MotorIOTalonFX(new TalonFX(RobotMap.TurretMap.kMotorPort));
        mResetSwitch = SwitchIO.digital(RobotMap.TurretMap.kResetSwitchPort);
        mTurret = new StaticTurret(mMotor, mResetSwitch);
        mResetSwitchSim = new DIOSim(RobotMap.TurretMap.kResetSwitchPort);
        mResetSwitchSim.setValue(false);
    }

    @AfterEach
    public void shutdown() {
        mMotor.close();
        mResetSwitch.close();
    }

    static Stream<Arguments> convertToValidAngleArguments() {
        return Stream.of(
                Arguments.of(0.0, 0.0),
                Arguments.of(90.0, 90.0),
                Arguments.of(-50.0, 0.0),
                Arguments.of(140.0, 90.0),
                Arguments.of(30.0, 30.0),
                Arguments.of(45.0, 45.0));
    }

    @ParameterizedTest
    @MethodSource("convertToValidAngleArguments")
    public void testConvertToValidAngle(double input, double expected) {
        assert StaticTurret.convertToValidAngle(input) == expected;
    }

    static Stream<Arguments> fieldRelativeAngleArguments() {
        return Stream.of(
                Arguments.of(new Translation2d(1, 0), new Translation2d(0, 0), 0.0),
                Arguments.of(new Translation2d(1, 1), new Translation2d(0, 0), 45.0),
                Arguments.of(new Translation2d(0, 1), new Translation2d(0, 0), 90.0),
                Arguments.of(new Translation2d(-1, 1), new Translation2d(0, 0), 135.0),
                Arguments.of(new Translation2d(-1, 0), new Translation2d(0, 0), 180.0),
                Arguments.of(new Translation2d(0, -1), new Translation2d(0, 0), -90.0),
                Arguments.of(new Translation2d(2, 2), new Translation2d(1, 1), 45.0),
                Arguments.of(new Translation2d(0, 0), new Translation2d(1, 1), -135.0));
    }

    @ParameterizedTest
    @MethodSource("fieldRelativeAngleArguments")
    public void testGetFieldRelativeTargetAngle(Translation2d target, Translation2d current, double expected) {
        double result = Rotate.getFieldRelativeTargetAngle(target, current);
        assert Math.abs(result - expected) < 0.001;
    }

    static Stream<Arguments> robotRelativeAngleArguments() {
        return Stream.of(
                Arguments.of(0.0, 0.0, 0.0),
                Arguments.of(90.0, 90.0, 0.0),
                Arguments.of(-50.0, 0.0, -50.0),
                Arguments.of(140.0, 90.0, 50.0),
                Arguments.of(30.0, 20.0, 10.0),
                Arguments.of(45.0, 30.0, 15.0));
    }

    @ParameterizedTest
    @MethodSource("robotRelativeAngleArguments")
    public void testRobotRelativeTargetAngle(double fieldRelativeAngle, double gyroAngle, double expected) {
        assert Rotate.getRobotRelativeTargetAngle(fieldRelativeAngle, gyroAngle) == expected;
    }

    @Test
    public void testZeroTurret() {
        assert !mTurret.isAtBase();
        mResetSwitchSim.setValue(true);
        mTurret.periodic();
        assert mTurret.isAtBase();
        assert mTurret.getPositionInDegrees() == 0;
    }
}