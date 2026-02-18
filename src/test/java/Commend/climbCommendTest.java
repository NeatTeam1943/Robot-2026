// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package Commend;

import static org.mockito.Mockito.mock;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import frc.robot.Commands.ClimbCommands.Climb;
import frc.robot.Subsystems.Climber;

/** Add your docs here. */
public class climbCommendTest {
    private Climb mClimbCommand;
    private Climber mClimber;

    @BeforeEach
    void setUp() {
        mClimber = mock(Climber.class);
        mClimbCommand = new Climb(mClimber, 0.5);
    }
    @AfterEach
    void shutdown() {
        mClimber.close();
    }
    
    @Test
    void executetest(){
        mClimbCommand.initialize();
        mClimbCommand.execute();
    }
}
