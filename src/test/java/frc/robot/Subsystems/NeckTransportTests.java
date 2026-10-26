package frc.robot.Subsystems;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.lib.io.MotorIOSparkMax;
import frc.lib.io.SwitchIO;
import frc.robot.RobotMap;

class NeckTransportTests {
    NeckTransporter mNeckTransport;
    MotorIOSparkMax mMotor;
    SwitchIO mBallSwitch;
    DIOSim mBallDetectedLimitswitch;

    @BeforeEach
    void setup() {
        mMotor = new MotorIOSparkMax(new SparkMax(RobotMap.NeckTransportMap.kMotorPort, MotorType.kBrushless));
        mBallSwitch = SwitchIO.digital(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort);
        mNeckTransport = new NeckTransporter(mMotor, mBallSwitch);
        mBallDetectedLimitswitch = new DIOSim(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort);
        mBallDetectedLimitswitch.setValue(false);
    }

    @AfterEach
    void shutdown() {
        mMotor.close();
        mBallSwitch.close();
    }

    @Test
    void isStartEmpty() {
        assert !mNeckTransport.isBallInEntranceToShooter();
    }

    @Test
    void isBallDetected() {
        mBallDetectedLimitswitch.setValue(true);
        assert mNeckTransport.isBallInEntranceToShooter();
    }

    @Test
    void isThereNoBall() {
        mBallDetectedLimitswitch.setValue(false);
        assert !mNeckTransport.isBallInEntranceToShooter();
    }
}
