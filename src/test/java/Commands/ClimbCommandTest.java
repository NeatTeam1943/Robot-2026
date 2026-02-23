// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package Commands;

import static org.mockito.ArgumentMatchers.doubleThat;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import frc.robot.Commands.ClimbCommands.Climb;
import frc.robot.Subsystems.Climber;

/** Add your docs here. */
public class ClimbCommandTest {
    private Climb mClimbCommand;
    private Climber mClimber;
    private final double mTargetPosition = 0.5;

    @BeforeEach
    void setUp() {
        mClimber = mock(Climber.class);
        mClimbCommand = new Climb(mClimber, mTargetPosition);
    }
    @AfterEach
    void shutdown() {
        mClimber.close();
    }
    
    @Test
    void isClimberNotMovingWhenInTargetPosition(){
        when(mClimber.getClimberPosition()).thenReturn(mTargetPosition);
        mClimbCommand.initialize();
        mClimbCommand.execute();
        verify(mClimber).climb(0);
    }

    @Test
    void isClimberMovingWhenNotInTargetPosition(){
        when(mClimber.getClimberPosition()).thenReturn(mTargetPosition / 2);
        mClimbCommand.initialize();
        mClimbCommand.execute();
        verify(mClimber).climb(doubleThat(dbl -> dbl != 0.0));
    }

    @Test
    void isClimberMovingUpwardsDirection(){
        when(mClimber.getClimberPosition()).thenReturn(mTargetPosition / 2);
        mClimbCommand.initialize();
        mClimbCommand.execute();
        verify(mClimber).climb(doubleThat(dbl -> dbl > 0.0));
    }

    @Test
    void isClimberMovingDownwardsDirection(){
        when(mClimber.getClimberPosition()).thenReturn(mTargetPosition * 2);
        mClimbCommand.initialize();
        mClimbCommand.execute();

        verify(mClimber).climb(doubleThat(dbl -> dbl < 0.0));
    }

    @Test
    void isNotFinishedTest (){
        when(mClimber.getClimberPosition()).thenReturn(mTargetPosition / 2);
        mClimbCommand.initialize();
        mClimbCommand.execute();
        mClimber.setClimberPosition(0.5);
        assert !mClimbCommand.isFinished();
    }
    
    @Test
    void isFinishedTest (){
        when(mClimber.getClimberPosition()).thenReturn(mTargetPosition);
        mClimbCommand.initialize();
        mClimbCommand.execute();
        assert mClimbCommand.isFinished();
    }
}
