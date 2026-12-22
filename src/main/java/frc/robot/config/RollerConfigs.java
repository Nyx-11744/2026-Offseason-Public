package frc.robot.config;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import frc.robot.utils.MiscUtils.ControlConfigBuilder;

public final class RollerConfigs {

  /** Enum for different roller states */
  public enum RollerStates {
    // Intake roller
    INTAKE(RadiansPerSecond.of(450)),
    INTAKE_ROLLER_SHUFFLE(RadiansPerSecond.of(250)),
    OUTTAKE(RadiansPerSecond.of(-300)),

    // Roller floor
    ROLLER_FLOOR_FORWARD(RadiansPerSecond.of(100)),
    ROLLER_FLOOR_REVERSE(RadiansPerSecond.of(-100)),

    // Upper indexer roller
    UPPER_INDEXER_FORWARD(RadiansPerSecond.of(350)),
    UPPER_INDEX_REVERSE(RadiansPerSecond.of(-300)),

    // Premeasured trench and tower shots
    FALLBACK_HUB_SHOT(RadiansPerSecond.of(270)),
    FALLBACK_PASS_SHOT(RadiansPerSecond.of(450)),

    // Other required stuff
    VELOCITY_TARGET(null),
    IDLE(RadiansPerSecond.of(0)),
    STOP(RadiansPerSecond.of(0));

    public final AngularVelocity rollerVelocity;

    private RollerStates(AngularVelocity velocity) {
      rollerVelocity = velocity;
    }
  }

  /** Base class for roller configurations */
  public abstract static class RollerConfigBase {
    public final MotorConfig[] motors;
    public final double momentOfInertia;
    public final double gearRatio;
    public final double measurementNoise;
    public final ControlConfigBuilder CONTROL_CONFIG;
    public final NeutralModeValue idleMode;
    public final AngularVelocity velocityTolerance;
    public final AngularAcceleration maxAccel;
    public final Current supplyCurrentLimit;
    public final Current statorCurrentLimit;
    public final boolean profiled;

    RollerConfigBase(
        MotorConfig[] motors,
        double momentOfInertia,
        double gearRatio,
        double measurementNoise,
        ControlConfigBuilder controlConfig,
        NeutralModeValue idleMode,
        AngularVelocity velocityTolerance,
        Current supplyCurrentLimit,
        Current statorCurrentLimit) {
      this.motors = motors;
      this.momentOfInertia = momentOfInertia;
      this.gearRatio = gearRatio;
      this.measurementNoise = measurementNoise;
      this.velocityTolerance = velocityTolerance;
      this.CONTROL_CONFIG = controlConfig;
      this.idleMode = idleMode;
      this.supplyCurrentLimit = supplyCurrentLimit;
      this.statorCurrentLimit = statorCurrentLimit;
      this.profiled = false;
      this.maxAccel = RadiansPerSecondPerSecond.of(0);
    }

    RollerConfigBase(
        MotorConfig[] motors,
        double momentOfInertia,
        double gearRatio,
        double measurementNoise,
        ControlConfigBuilder controlConfig,
        NeutralModeValue idleMode,
        AngularVelocity velocityTolerance,
        Current supplyCurrentLimit,
        Current statorCurrentLimit,
        AngularAcceleration maxAcceleration) {
      this.motors = motors;
      this.momentOfInertia = momentOfInertia;
      this.gearRatio = gearRatio;
      this.measurementNoise = measurementNoise;
      this.velocityTolerance = velocityTolerance;
      this.CONTROL_CONFIG = controlConfig;
      this.idleMode = idleMode;
      this.supplyCurrentLimit = supplyCurrentLimit;
      this.statorCurrentLimit = statorCurrentLimit;
      this.profiled = true;
      this.maxAccel = maxAcceleration;
    }
  }

  /** Configuration for the intake rollers */
  public static final class IntakeRollerConfig extends RollerConfigBase {

    public static final ControlConfigBuilder CONTROL_CONFIG = new ControlConfigBuilder()
        .kP(0.01, 0.5)
        .kS(0.18, 0)
        .kV(0.069, 12.0 / 201.575);

    public static final int[] CAN_IDS = RobotConfig.CAN.INTAKE_ROLLER_MOTOR_IDS;
    public static final MotorConfig[] MOTOR_CONFIGS = { new MotorConfig(CAN_IDS[0], true), new MotorConfig(CAN_IDS[1], true) };

    public IntakeRollerConfig() {
      super(
          MOTOR_CONFIGS,
          0.04,
          16.0/25.0,
          0.0,
          CONTROL_CONFIG,
          NeutralModeValue.Coast,
          RobotConfig.Accuracy.Intake.ROLLER_VELOCITY_TOLERANCE,
          Amps.of(25),
          Amps.of(30));
    }
  }

  /** Configuration for the roller floor */
  public static final class RollerFloorConfig extends RollerConfigBase {

    public static final ControlConfigBuilder CONTROL_CONFIG = new ControlConfigBuilder()
        .kP(0, 0.5)
        .kI(0)
        .kD(0)
        .kS(0.31, 0)
        .kV(0.365, 12.0 / 201.575);

    public static final int[] CAN_IDS = RobotConfig.CAN.ROLLER_FLOOR_IDS;
    public static final MotorConfig[] MOTOR_CONFIGS = {
        new MotorConfig(CAN_IDS[0], false),
        new MotorConfig(CAN_IDS[1], true)
    };

    public RollerFloorConfig() {
      super(
          MOTOR_CONFIGS,
          0.04,
          3,
          0.0,
          CONTROL_CONFIG,
          NeutralModeValue.Coast,
          RobotConfig.Accuracy.Hopper.ROLLER_VELOCITY_TOLERANCE,
          Amps.of(30),
          Amps.of(45));
    }
  }

  public static final class UpperIndexerRollerConfig extends RollerConfigBase {

    public static final ControlConfigBuilder CONTROL_CONFIG = new ControlConfigBuilder()
        .kP(0.1, 1)
        .kS(0.26, 0)
        .kV(0.102, 0.02);

    private static final int[] CAN_IDS = RobotConfig.CAN.UPPER_INDEXER_ROLLERS;

    private static final MotorConfig[] MOTOR_CONFIGS = { new MotorConfig(CAN_IDS[0], true) };

    public UpperIndexerRollerConfig() {
      super(
          MOTOR_CONFIGS,
          0.04,
          1,
          0.0,
          CONTROL_CONFIG,
          NeutralModeValue.Coast,
          RobotConfig.Accuracy.Hopper.ROLLER_VELOCITY_TOLERANCE,
          Amps.of(40),
          Amps.of(40));
    }
  }

  /** Configuration for the shooter rollers */
  public static final class ShooterConfig extends RollerConfigBase {

    public static final ControlConfigBuilder CONTROL_CONFIG = new ControlConfigBuilder()
        .kP(0.1, 0.5)
        .kI(0)
        .kD(0)
        .kS(0.19, 0)
        .kV(0.115, 0);

    private static final int[] CAN_IDS = RobotConfig.CAN.SHOOTER_ROLLER_MOTOR_IDS;
    private static final MotorConfig[] MOTOR_CONFIGS = {
        new MotorConfig(CAN_IDS[0], false), // 9
        new MotorConfig(CAN_IDS[1], false), // 10
        new MotorConfig(CAN_IDS[2], true), // 11
        new MotorConfig(CAN_IDS[3], true) // 12
    };

    public ShooterConfig() {
      super(
          MOTOR_CONFIGS,
          .608,
          1,
          0.0,
          CONTROL_CONFIG,
          NeutralModeValue.Coast,
          RobotConfig.Accuracy.Shooter.ROLLER_VELOCITY_TOLERANCE,
          Amps.of(60),
          Amps.of(70),
          RadiansPerSecondPerSecond.of(80));
    }
  }

  /** Enum for different roller implementations */
  public enum RollerImplementations {
    ROLLER_FLOOR(new RollerFloorConfig()),
    UPPER_INDEXER(new UpperIndexerRollerConfig()),
    INTAKE(new IntakeRollerConfig()),
    SHOOTER(new ShooterConfig());

    public final RollerConfigBase config;

    private RollerImplementations(RollerConfigBase config) {
      this.config = config;
    }
  }

  /**
   * A record representing the configuration for a single roller motor
   * Stores the CAN ID and whether the motor is inverted or not
   */
  public record MotorConfig(int canId, boolean inverted) {
  }
}
