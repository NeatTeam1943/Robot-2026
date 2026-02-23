package Subsystems;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.robot.RobotMap;
import frc.robot.Subsystems.NeckTransporter;

class NeckTransportTests {
    NeckTransporter mNeckTransport;
    DIOSim mBallDetectedLimitswitch;

    @BeforeEach
    void setup() {
        mNeckTransport = new NeckTransporter();
        mBallDetectedLimitswitch = new DIOSim(RobotMap.NeckTransportMap.kExitPhotoSwitchPort);
        mBallDetectedLimitswitch.setValue(false);
    }

    @AfterEach
    void shutdown() {
        mNeckTransport.close();
    }

    @Test
    void isStartEmpty() {
        assert !mNeckTransport.isBallInEntranceToShooter();
    }

    @Test
    void isBallDetected() {
        mBallDetectedLimitswitch.setValue(true);
        assert mNeckTransport.isBallInEntranceToShooter();
    }

    @Test
    void isThereNoBall() {
        mBallDetectedLimitswitch.setValue(false);
        assert !mNeckTransport.isBallInEntranceToShooter();
    }

}