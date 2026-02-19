package Subsystems;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.robot.RobotMap.IntakeMap.intakeAxis;
import frc.robot.Subsystems.intake.IntakeAxis;

import static org.junit.jupiter.api.Assertions.assertEquals;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

public class IntakeAxisTests {
    IntakeAxis mIntakeAxis;
    DIOSim mIntakeFoldedMagnetSim;

    @BeforeEach
    void setup(){
        mIntakeAxis = new IntakeAxis();
        mIntakeFoldedMagnetSim = new DIOSim(intakeAxis.kMagnetSwitchPort);
    }
    
    @AfterEach
    void shutdown(){
        mIntakeAxis.close();
    }

    @Test
    void IsIntakeInPlace(){
        mIntakeFoldedMagnetSim.setValue(true);

        boolean Magnet0n = mIntakeAxis.isFolded();
        double AxisPosition = mIntakeAxis.getIntakeAxisPosition();
        assert Magnet0n;
        assertEquals(0.0, AxisPosition);
    }

    @Test
    void IsIntakeNotInPlace(){
        mIntakeFoldedMagnetSim.setValue(false);

        boolean Magnet0n = mIntakeAxis.isFolded();
        double AxisPosition = mIntakeAxis.getIntakeAxisPosition();
        assert !Magnet0n;
        assertEquals(0.0, AxisPosition);
    }

}
