package Subsystems;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.robot.RobotMap;
import frc.robot.Subsystems.Shooter.Shooter;

public class ShooterTests {

    private Shooter mShooter;
    private DIOSim photoSim;

    @BeforeEach
    void setup() {
        mShooter = new Shooter();
        // Access the photo switch via simulation
        photoSim = new DIOSim(RobotMap.ShooterMap.kBallDetectorSwitchPort); // must match ShooterMap port
    }

    @AfterEach
    void shutdown() {
        mShooter.close();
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