package frc.robot.Subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import frc.robot.Subsystems.TestIO.FakeMotor;
import frc.robot.Subsystems.TestIO.FakeSwitch;
import frc.robot.Subsystems.intake.IntakeAxis;

public class IntakeAxisTests {
    IntakeAxis mIntakeAxis;
    FakeMotor mMotor;
    FakeSwitch mFoldedMagnet;

    @BeforeEach
    void setup() {
        mMotor = new FakeMotor();
        mFoldedMagnet = new FakeSwitch();
        mIntakeAxis = new IntakeAxis(mMotor, mFoldedMagnet);
    }

    @Test
    void IsIntakeInPlace() {
        mFoldedMagnet.value = false; // active-low: false means folded
        mIntakeAxis.periodic();

        assert mIntakeAxis.isFolded();
        assertEquals(0.0, mIntakeAxis.getIntakeAxisPosition());
    }

    @Test
    void IsIntakeNotInPlace() {
        mFoldedMagnet.value = true;
        mIntakeAxis.periodic();

        assert !mIntakeAxis.isFolded();
    }

    @Test
    void FoldingZeroesTheEncoder() {
        mFoldedMagnet.value = true;
        mMotor.rotorPositionRotations = -3;
        mIntakeAxis.periodic();
        mFoldedMagnet.value = false;
        mIntakeAxis.periodic();

        assertEquals(0.0, mMotor.lastPositionReset);
    }
}
