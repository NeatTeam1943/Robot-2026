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
        isEqual();
    }

    @Test 
    void testClimberMovement(){
        spin(0.5);
        isBigger();
    }

    @Test
    void goDown(){
        spin(-0.5);
        isEqual();
    }

    @Test 
    void climb (){
        spin(0.7);
        isBigger();
        spin(-0.5);
        isBigger();
    }

    @Test
    void stopClimb(){}

    private void spin (double speed){
        mClimber.climb(speed);
    }
    private void isBigger (){
        assert mClimber.getClimberPosition() > 0;
    }
    private void isEqual (){
        assert mClimber.getClimberPosition() == 0;
    }   
}