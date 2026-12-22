package frc.robot.subsystems.roller.real;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.config.RobotConfig;
import frc.robot.config.RollerConfigs.MotorConfig;
import frc.robot.config.RollerConfigs.RollerConfigBase;
import frc.robot.config.RollerConfigs.RollerImplementations;
import frc.robot.subsystems.roller.RollerDataAutoLogged;
import frc.robot.subsystems.roller.RollerIO;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TalonWrapper;

/**
 * Implementation of RollerIO for multiple TalonFX motors.
 */
public class RollerReal implements RollerIO {

  private RollerDataAutoLogged data;
  private List<TalonWrapper> motors = new ArrayList<>();

  /**
   * Constructor to make a new RollerReal object.
   *
   * @param implementation the roller implementation to construct
   * @param data the data object to log into
   */
  public RollerReal(RollerImplementations implementation, RollerDataAutoLogged data) {
    RollerConfigBase config = implementation.config;
    this.data = data;
    data.numMotors = config.motors.length;

    for (int i = 0; i < data.numMotors; i++) {
      MotorConfig motorConfig = config.motors[i];
      TalonWrapper motor = TalonWrapper.of(motorConfig.canId(), RobotConfig.CAN.CANIVORE_BUS_NAME);

      motor.setGearRatio(config.gearRatio);
      motor.setSupplyCurrentLimit(config.supplyCurrentLimit.in(Amps));
      motor.setStatorCurrentLimit(config.statorCurrentLimit.in(Amps));

      if (i == 0) {
        motor.setInverted(motorConfig.inverted());
      } else {
        motor.follow(motors.get(0), motorConfig.inverted());
      }

      motors.add(motor);
    }

    this.data.appliedVolts = new double[data.numMotors];
    this.data.statorCurrentAmps = new double[data.numMotors];
    this.data.supplyCurrentAmps = new double[data.numMotors];
  }

  /**
   * Updates the RollerData with the latest motor telemetry.
   */
  @Override
  public void updateData() {
    Angle positionAccum = Radians.of(0);
    AngularVelocity velocityAccum = RadiansPerSecond.of(0.0);
    AngularAcceleration accelAccum = RadiansPerSecondPerSecond.of(0.0);
    
    int disconnected = 0;

    for (int i = 0; i < data.numMotors; i++) {
      TalonWrapper motor = motors.get(i);

      if (!motor.isConnected()) {
        disconnected++;
        continue;
      }

      // getPosition/getVelocity return mechanism rotations and rotations/s.
      positionAccum = positionAccum.plus(motor.getPosition());
      velocityAccum = velocityAccum.plus(motor.getVelocity());
      accelAccum = accelAccum.plus(motor.getAcceleration());
      data.supplyCurrentAmps[i] = motor.getCurrent().in(Amps);
      data.statorCurrentAmps[i] = motor.getStatorCurrent().in(Amps);
      data.appliedVolts[i] = motor.getAppliedVolts().in(Volts);
    }

    int connected = data.numMotors - disconnected;
    if (connected > 0) {
      data.position = positionAccum.div(connected);
      data.velocity = velocityAccum.div(connected);
      data.accel = accelAccum.div(connected);
    }
  }

  /**
   * Sets velocity on the leader motor. Followers mirror it automatically.
   *
   * @param velocity the desired output velocity
   */
  @Override
  public void setVelocity(AngularVelocity velocity) {
    motors.get(0).setVelocityPID(velocity);
  }

  @Override
  public void setVelocityProfiled(AngularVelocity velocity, AngularAcceleration maxAccel) {
    motors.get(0).setVelocityMotionMagic(velocity, maxAccel);
  }

  /**
   * Sets voltage on the leader motor. Followers mirror it automatically.
   *
   * @param velocity the desired output velocity
   */
  @Override
  public void setVoltage(double volts) {
    motors.get(0).setVoltage(volts);
  }


  /**
   * Sets the neutral mode on all motors.
   *
   * @param neutralMode brake or coast
   */
  @Override
  public void setMotorIdleMode(NeutralModeValue neutralMode) {
    for (TalonWrapper motor : motors) {
      motor.setBrakeMode(neutralMode);
    }
  }

  /*
   * Set the PID/FF values of a roller.
   */
  @Override
  public void setParams(ControlConfig params){
    motors.get(0).setParams(params);
  }
}