package frc.robot.Subsystems;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.SwitchIO;
import frc.robot.RobotMap;

public class ShooterTest {

    private Shooter shooter;
    private MotorIOTalonFX mMotor;
    private SwitchIO mBallDetector;
    private DIOSim mBallDetectorSwitch;

    @BeforeEach
    void setup() {
        mMotor = new MotorIOTalonFX(new TalonFX(RobotMap.ShooterMap.kMasterMotorPort));
        mBallDetector = SwitchIO.digital(RobotMap.ShooterMap.kBallDetectorSwitchPort);
        shooter = new Shooter(mMotor, mBallDetector);
        mBallDetectorSwitch = new DIOSim(RobotMap.ShooterMap.kBallDetectorSwitchPort);

        mBallDetectorSwitch.setValue(false);
    }

    @AfterEach
    void shutdown() {
        mMotor.close();
        mBallDetector.close();
    }

    @Test
    void startEmptyTest() {
        assert !shooter.isShooterLoaded();
    }

    @Test
    void testBallDetection() {
        loadBall();
        assert shooter.isShooterLoaded();
        unLoadBall();
        assert !shooter.isShooterLoaded();
    }

    private void loadBall() {
        mBallDetectorSwitch.setValue(true);
    }

    private void unLoadBall() {
        mBallDetectorSwitch.setValue(false);
    }
}
