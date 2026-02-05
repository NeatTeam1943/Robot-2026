package Subsystems;
import static org.junit.jupiter.api.Assertions.assertEquals;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;

class NeckTransportTests {
    TalonFX mMotor;
    DigitalInput mLimitswitch;

    @BeforeEach

    void setup() {
        mMotor = new TalonFX(1);
        mLimitswitch = new DigitalInput(0);
    }

    @AfterEach
    void shutdown() {
        mMotor.close();
        mLimitswitch.close();
    }

    @Test
    void IsLimitSwitchPressed() {
        assert mLimitswitch.get();
        System.out.println("Limit switch is pressed");
    }

    @Test
    void Ismotormoving() {
        double velocity = mMotor.getVelocity().getValueAsDouble();
        assertEquals(0.0, velocity);
        System.out.println("Motor is not moving");
    }
}