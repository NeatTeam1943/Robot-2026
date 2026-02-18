package Subsystems;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.robot.RobotMap;
import frc.robot.Subsystems.Shooter;

public class ShooterTest {
    
    private Shooter shooter;
    private DIOSim mBallDetectorSwitch;

    @BeforeEach    
    void setup(){
        shooter = new Shooter();
        mBallDetectorSwitch = new  DIOSim(RobotMap.ShooterMap.kBallDetectorSwitchPort);

        mBallDetectorSwitch.setValue(false);
    }

    @AfterEach
    void shutdown(){
        shooter.close();
    }

    @Test
    void startEmptyTest(){
        assert !shooter.isShooterLoaded();
    } 

    @Test
    void testBallDetection(){
        loadBall();
        assert shooter.isShooterLoaded();
        unLoadBall(); 
        assert !shooter.isShooterLoaded();
    }


    private void loadBall(){
        mBallDetectorSwitch.setValue(true);
    }

    private void unLoadBall(){
        mBallDetectorSwitch.setValue(false);
    }

}
