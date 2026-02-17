package Subsystem;

import frc.robot.Subsystems.Climber;
import frc.robot.RobotMap;
import frc.robot.RobotMap.ClimbMap;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

public class ClimberTests{
    Climber mClimber;
    TalonFXSimState mSimState;

    @BeforeEach
    void setup(){
        mClimber = new Climber();
        mSimState = (new TalonFX(RobotMap.ClimbMap.kMotorPort).getSimState());
    }

    @AfterEach
    void shutdown(){
        mClimber.close();
    }

    @Test
    void testStartingPosition(){
        isitEqual();
    }

    @Test 
    void testClimberMovement(){
        spin(0.5);
        isitBigger();
    }

    @Test
    void goDown(){
        spin(-0.5);
        isitSmaller();
    }

    @Test 
    void climb (){
        spin(0.7);
        isitBigger();
        spin(-0.5);
        isitBigger();
    }

    @Test
    void stopClimb(){
        spin(0.6);
        isitBigger();
        spin(-0.8);
        isitEqual();
    }

    private void spin (double speed){
        mClimber.climb(speed);
    }
    private void isitBigger (){
        assert mClimber.getClimberPosition() > 0;
    }
    private void isitEqual (){
        assert mClimber.getClimberPosition() == 0;
    }   
    private void isitSmaller (){
        assert mClimber.getClimberPosition() < 0;
    }
}