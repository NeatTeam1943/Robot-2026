package frc.robot.Subsystems;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import frc.robot.Subsystems.TestIO.FakeMotor;
import frc.robot.Subsystems.TestIO.FakeSwitch;

class NeckTransportTests {
    NeckTransporter mNeckTransport;
    FakeSwitch mBallDetectedSwitch;

    @BeforeEach
    void setup() {
        mBallDetectedSwitch = new FakeSwitch();
        mNeckTransport = new NeckTransporter(new FakeMotor(), mBallDetectedSwitch);
    }

    @Test
    void isStartEmpty() {
        assert !mNeckTransport.isBallInEntranceToShooter();
    }

    @Test
    void isBallDetected() {
        mBallDetectedSwitch.value = true;
        mNeckTransport.periodic();
        assert mNeckTransport.isBallInEntranceToShooter();
    }

    @Test
    void isThereNoBall() {
        mBallDetectedSwitch.value = false;
        mNeckTransport.periodic();
        assert !mNeckTransport.isBallInEntranceToShooter();
    }
}
