package frc.robot.SubSystems;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.simulation.DIOSim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

public class IntakeTests {
    TalonFX mMotor;
    TalonFX mAxisMotor;
    DigitalInput mMagnetSwitch;
    DIOSim mMagnetSim;

    @BeforeEach
    void setup(){
        mMotor = new TalonFX(0);
        mAxisMotor = new TalonFX(1);
        mMagnetSwitch = new DigitalInput(3);
        mMagnetSim = new DIOSim(mMagnetSwitch);
    }
    
    @AfterEach
    void shutdown(){
        mMotor.close();
        mAxisMotor.close();
        mMagnetSwitch.close();
    }

    @Test
    void IsIntakeInPlace(){
        mMagnetSim.setValue(true);
        mAxisMotor.setPosition(0);

        boolean Magnet0n = mMagnetSwitch.get();
        double encoderPosition =mAxisMotor.getPosition().getValueAsDouble();

        assertTrue(Magnet0n);
        assertEquals(0.0, encoderPosition);
    }

}
