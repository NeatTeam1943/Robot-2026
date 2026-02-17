package Subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import com.ctre.phoenix6.hardware.TalonFX;

public class ClimberTests{
    TalonFX mMotor;

    @BeforeEach
    void setup(){
        mMotor = new TalonFX(0);
    }

    @AfterEach
    void shutdown(){
        mMotor.close();
    }

    @Test
    void IsMotorMoving(){
        double velocity = mMotor.getVelocity().getValueAsDouble();
        
        assertEquals(0.0, velocity);
        System.out.println("Motor is not moving");
    }
}