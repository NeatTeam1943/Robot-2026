package Subsystem;

public class ClimberTests{
    TalonFX mMotor;

    @BeforeEach
    void setup(){
        mMotor = new TalonFX(0);
    }

    @AfterEach
    void shutdown(){
        mMotor.close();
    }

    @Test
    void IsMotorMoving(){
        double velocity = mMotor.getVelocity().getValueAsDouble();
        
        assertEquals(0.0, velocity);
        System.out.println("Motor is not moving");
    }
}