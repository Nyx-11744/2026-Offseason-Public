package frc.robot.config;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.*;

public final class RobotConfig {
  public static boolean REPLAY_MODE = false;

  public enum RobotType {
    REAL,
    SIM
  }

  public enum ControlMode {
    BOTH,
    PILOT_ONLY,
    OPERATOR_ONLY,
    SIM,
    NONE
  }

  public static final class General {
    public static final double SUBSYSTEM_LOOP_TIME_S = 0.02;

    public static final double ODOMETRY_FREQUENCY_HZ = 250;

    public static final double VISION_LOOP_TIME_S = 0.02;

    public static final double NOMINAL_BUS_VOLTAGE = 12.0;
  }

  // This class is deprecated, we're not using it rn
  public static final class CurrentLimits {
    public static final int DEFAULT_HIGH = 60;
    public static final int DEFAULT_MED = 40;
    public static final int DEFAULT_LOW = 20;

    public static final int DRIVE_STALL_CURRENT = 40;
    public static final int DRIVE_FREE_CURRENT = 40;

    public static final int TURN_STALL_CURRENT = 30;
    public static final int TURN_FREE_CURRENT = 30;

    public static final int CLIMB_CURRENT = DEFAULT_HIGH;
    public static final int ARM_CURRENT = DEFAULT_MED;
    public static final int SHOOTER_HOOD_CURRENT = DEFAULT_MED;
    public static final int INTAKE_ARM_CURRENT = DEFAULT_MED;
  }

  public static final class CAN {
    public static final int TIMEOUT_MS = 250;
    public static final int LONG_TIMEOUT_MS = 1000;
    public static final int CONFIG_TIMEOUT_MS = 5000;

    public static final String CANIVORE_BUS_NAME = "canivore";

    public static final int CANDLE_MOTOR_ID = 1;
    public static final int PIGEON_ID = 2;
    
    public static final int INTAKE_ARM_MOTOR_ID = 3;
    public static final int INTAKE_THROUGHBORE_ID = 4;
    public static final int[] INTAKE_ROLLER_MOTOR_IDS = { 5, 6 };

    public static final int[] ROLLER_FLOOR_IDS = { 7, 8 };
  
    public static final int[] SHOOTER_ROLLER_MOTOR_IDS = { 9, 10, 11, 12 };

    public static final int HOOD_ID = 13;
    public static final int[] UPPER_INDEXER_ROLLERS = { 14 };
    
    
    /** Module Settings: order is FL, FR, BL, BR */
    public static final int[] DRIVE_MOTOR_IDS = { 30, 40, 50, 60 };
    public static final int[] TURN_MOTOR_IDS = { 31, 41, 51, 61 };
    public static final int[] CANCODER_IDS = { 32, 42, 52, 62 };
  }

  /** Configuration for driver/operator controllers. */
  public static final class Input {
    public static final int PILOT_PORT = 0;
    public static final int OPERATOR_PORT = 1;

    public static final double DEADBAND = 0.1;

    public static final double TRANSLATE_EXPO = 2.5;
    public static final double ROTATE_EXPO = 4;
  }

  /** Feature toggles and refresh rates that affect robot performance */
  public static final class Optimizations {
    public static final boolean USE_VISION = true;
    
    //NOTE: check where the below is being used, see if stuff needs to change for TalonFX PID loops/CAN FD via CANivore
    public static final int NON_ESSENTIAL_CAN_REFRESH_HZ = 50;
    public static final int ESSENTIAL_CAN_REFRESH_HZ = 150; 
  }

  /** Acceptable tolerances for various robot actions */
  public static final class Accuracy {
    // default 3 mm/s tolerance for any subsystem movement
    public static final LinearVelocity DEFAULT_MOVEMENT_TOLERANCE = InchesPerSecond.of(0.1);

    public static final class Swerve {
      public static final Distance TRANSLATE_TOLERANCE = Inches.of(1);
      public static final Angle ROTATION_TOLERANCE = Degrees.of(1.5);
      public static final Angle MODULE_ROTATION_TOLERANCE = Degrees.of(.75);
    }

    public static final class Shooter {
      public static final Angle HOOD_ANGLE_TOLERANCE = Degrees.of(0.75);
      public static final AngularVelocity HOOD_VELOCITY_TOLERANCE = RadiansPerSecond.of(0.1);
      public static final AngularVelocity ROLLER_VELOCITY_TOLERANCE = RadiansPerSecond.of(30);
    }

    public static final class Intake {
      public static final Angle ARM_ANGLE_TOLERANCE = Degrees.of(5);
      public static final AngularVelocity ARM_VELOCITY_TOLERANCE = DegreesPerSecond.of(0.5);
      public static final AngularVelocity ROLLER_VELOCITY_TOLERANCE = RadiansPerSecond.of(0.1);
    }

    public static final class Climb {
      public static final Distance CLIMB_HEIGHT_TOLERANCE = Inches.of(0.5);
      public static final LinearVelocity CLIMB_VELOCITY_TOLERANCE = InchesPerSecond.of(0.1);
    }

    public static final class Hopper {
      public static final AngularVelocity ROLLER_VELOCITY_TOLERANCE = RadiansPerSecond.of(0.1);
    }
  }
}
