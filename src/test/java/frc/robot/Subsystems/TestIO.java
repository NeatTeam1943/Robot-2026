package frc.robot.Subsystems;

import frc.robot.IO.MotorIO;
import frc.robot.IO.SwitchIO;

/** Hand-driven IO for unit tests: no hardware, no HAL. */
final class TestIO {
    private TestIO() {
    }

    /** A switch whose reading the test sets directly. */
    static final class FakeSwitch implements SwitchIO {
        boolean value;

        @Override
        public void updateInputs(SwitchIOInputs inputs) {
            inputs.value = value;
        }
    }

    /** A motor that remembers its last command and reports a position the test sets directly. */
    static final class FakeMotor implements MotorIO {
        double rotorPositionRotations;
        double lastDutyCycle;
        double lastPositionReset = Double.NaN;

        @Override
        public void updateInputs(MotorIOInputs inputs) {
            inputs.connected = true;
            inputs.rotorPositionRotations = rotorPositionRotations;
            inputs.positionRotations = rotorPositionRotations;
        }

        @Override
        public void setDutyCycle(double dutyCycle) {
            lastDutyCycle = dutyCycle;
        }

        @Override
        public void setPosition(double rotations) {
            lastPositionReset = rotations;
            rotorPositionRotations = rotations;
        }
    }
}
