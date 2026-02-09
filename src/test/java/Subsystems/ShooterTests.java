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
import frc.robot.Subsystems.Shooter.Shooter;

public class ShooterTests {

    private Shooter mShooter;
    private DigitalInput photoSwitch;
    private DIOSim photoSim;

    @BeforeEach
    void setup() {
        mShooter = new Shooter();

        // Access the photo switch via simulation
        photoSwitch = new DigitalInput(2); // must match ShooterMap port
        photoSim = new DIOSim(photoSwitch);
    }

    @AfterEach
    void shutdown() {
        photoSwitch.close();
    }

    @Test
    void shootSetsBothMotorsToSameSpeed() {
        double speed = 0.6;

        mShooter.shoot(speed);

        double masterOutput =
            mShooter.mShooterMaster.getDutyCycle().getValueAsDouble();
        double followerOutput =
            mShooter.mShooterFollower.getDutyCycle().getValueAsDouble();

        assertEquals(masterOutput, followerOutput, 0.001);
    }

    @Test
    void isBallInShooterReturnsTrueWhenPhotoSwitchIsTriggered() {
        photoSim.setValue(true);
        assertTrue(mShooter.isBallInShooter());
    }

    @Test
    void isBallInShooterReturnsFalseWhenPhotoSwitchIsNotTriggered() {
        photoSim.setValue(false);
        assertFalse(mShooter.isBallInShooter());
    }
}