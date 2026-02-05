package Subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.simulation.DIOSim;

public class ShooterTests {
    TalonFX mShooterMaster;
    TalonFX mShooterFollower;
    DigitalInput mPhotoSwitch;
    DIOSim mPhotoSim;

    @BeforeEach
    void setup(){
        mShooterMaster = new TalonFX(0);
        mShooterFollower = new TalonFX(1);
        mPhotoSwitch = new DigitalInput(2);
        mPhotoSim = new DIOSim(mPhotoSwitch);
    }

    @AfterEach
    void shutdown(){
        mShooterMaster.close();
        mShooterFollower.close();
        mPhotoSwitch.close();

    }

    @Test
    void IsFollowerFollowing(){
        mShooterMaster.set(0.5);
        double masterOut = mShooterMaster.getDutyCycle().getValueAsDouble();
        double followerOut = mShooterFollower.getDutyCycle().getValueAsDouble();
        assertEquals(masterOut, followerOut);
        System.out.println("Follower is following");
    }

    @Test
    void IsPhotoSwitchWorking(){
        mPhotoSim.setValue(true);
        assertTrue(mPhotoSwitch.get());

        mPhotoSim.setValue(false);
        assertFalse(mPhotoSwitch.get());

        System.out.println("Simulation is working");
    }
}
