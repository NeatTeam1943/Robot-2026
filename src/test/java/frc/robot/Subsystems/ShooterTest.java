package frc.robot.Subsystems;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import frc.robot.Subsystems.TestIO.FakeMotor;
import frc.robot.Subsystems.TestIO.FakeSwitch;

public class ShooterTest {

    private Shooter shooter;
    private FakeSwitch mBallDetectorSwitch;

    @BeforeEach
    void setup() {
        mBallDetectorSwitch = new FakeSwitch();
        shooter = new Shooter(new FakeMotor(), mBallDetectorSwitch);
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
        mBallDetectorSwitch.value = true;
        shooter.periodic();
    }

    private void unLoadBall() {
        mBallDetectorSwitch.value = false;
        shooter.periodic();
    }
}
