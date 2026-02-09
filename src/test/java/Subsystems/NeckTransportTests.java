package Subsystems;
import static org.junit.jupiter.api.Assertions.assertTrue;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.robot.RobotMap;
import frc.robot.Subsystems.NeckTransportSubsystem;

class NeckTransportTests {
    DIOSim mLimitswitch;
    NeckTransportSubsystem mNeckTransport;

    @BeforeEach
    void setup() {
        mNeckTransport = new NeckTransportSubsystem();
        mLimitswitch = new DIOSim(RobotMap.NeckTransportMap.kExitPhotoSwitchPort);
    }

    @AfterEach
    void shutdown() {
        mNeckTransport.close();
    }

    @Test
    void DoWerecognizeBall() {
        mLimitswitch.setValue(true);
        assertTrue(mNeckTransport.IsBallInEntranceToShooter());
    }

}