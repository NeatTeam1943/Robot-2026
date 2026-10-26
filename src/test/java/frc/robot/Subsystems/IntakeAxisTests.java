package frc.robot.Subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.SwitchIO;
import frc.robot.RobotMap.IntakeMap.intakeAxis;
import frc.robot.Subsystems.intake.IntakeAxis;

public class IntakeAxisTests {
    IntakeAxis mIntakeAxis;
    MotorIOTalonFX mMotor;
    SwitchIO mFoldedMagnet;
    DIOSim mIntakeFoldedMagnetSim;

    @BeforeEach
    void setup() {
        mMotor = new MotorIOTalonFX(new TalonFX(intakeAxis.kAxisPort));
        mFoldedMagnet = SwitchIO.digital(intakeAxis.kMagnetSwitchPort);
        mIntakeAxis = new IntakeAxis(mMotor, mFoldedMagnet);
        mIntakeFoldedMagnetSim = new DIOSim(intakeAxis.kMagnetSwitchPort);
    }

    @AfterEach
    void shutdown() {
        mMotor.close();
        mFoldedMagnet.close();
    }

    @Test
    void IsIntakeInPlace() {
        mIntakeFoldedMagnetSim.setValue(false); // active-low: false means folded

        assert mIntakeAxis.isFolded();
        assertEquals(0.0, mIntakeAxis.getIntakeAxisPosition());
    }

    @Test
    void IsIntakeNotInPlace() {
        mIntakeFoldedMagnetSim.setValue(true);

        assert !mIntakeAxis.isFolded();
    }
}
