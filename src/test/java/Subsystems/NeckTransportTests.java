package Subsystems;
import static org.junit.jupiter.api.Assertions.assertEquals;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.robot.RobotMap;
import frc.robot.Subsystems.NeckTransportSubsystem;

class NeckTransportTests {
    TalonFX mMotor;
    DIOSim mLimitswitch;
    NeckTransportSubsystem mNeckTransport;

    @BeforeEach

    void setup() {
        mNeckTransport = new NeckTransportSubsystem();
        mMotor = new TalonFX(RobotMap.NeckTransportMap.kMotorPort);
        mLimitswitch = new DIOSim(RobotMap.NeckTransportMap.kExitPhotoSwitchPort);
    }

    @AfterEach
    void shutdown() {
        mNeckTransport.close();
    }

    @Test
    void DoWerecognizeball() {
        mLimitswitch.setValue(true);
        assert mNeckTransport.IsBallInEntranceToShooter();
        System.out.println("Limit switch is pressed");
    }

    @Test
    void Ismotormoving() {
        double velocity = mMotor.getVelocity().getValueAsDouble();
        assertEquals(0.0, velocity);
        System.out.println("Motor is not moving");
    }
}