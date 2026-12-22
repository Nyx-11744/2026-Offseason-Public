package frc.robot.subsystems.roller.sim;

import static edu.wpi.first.units.Units.*;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.config.RobotConfig;
import frc.robot.config.RollerConfigs.MotorConfig;
import frc.robot.config.RollerConfigs.RollerConfigBase;
import frc.robot.config.RollerConfigs.RollerImplementations;
import frc.robot.subsystems.roller.RollerDataAutoLogged;
import frc.robot.subsystems.roller.RollerIO;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TalonWrapper;

/**
 * Implementation of RollerIO for a simulated roller
 */
public class RollerSim implements RollerIO {
  private final RollerDataAutoLogged data;
  private final List<TalonWrapper> motors = new ArrayList<>();

  private final double gearRatio;
  private final FlywheelSim flywheelSim;

  private Angle mechanismPosition = Radians.of(0);

  /**
   * Constructor to make a new RollerSim object
   *
   * @param implementation The implementation of the roller to construct
   * @param data the data object to log into
   */
  public RollerSim(RollerImplementations implementation, RollerDataAutoLogged data) {
    this.data = data;

    RollerConfigBase config = implementation.config;
    this.gearRatio = config.gearRatio;

    DCMotor gearbox = DCMotor.getKrakenX60(config.motors.length);
    LinearSystem<N1, N1, N1> flyWheelSystem = LinearSystemId.createFlywheelSystem(
        gearbox, config.momentOfInertia, config.gearRatio);
    flywheelSim = new FlywheelSim(flyWheelSystem, gearbox, config.measurementNoise);

    data.numMotors = config.motors.length;

    for (int i = 0; i < data.numMotors; i++) {
      MotorConfig motorConfig = config.motors[i];
      TalonWrapper motor = TalonWrapper.of(motorConfig.canId(), RobotConfig.CAN.CANIVORE_BUS_NAME);

      motor.setGearRatio(config.gearRatio)
          .setBrakeMode(config.idleMode)
          .setParams(config.CONTROL_CONFIG.get());

      if (i == 0) {
        motor.setInverted(motorConfig.inverted());
      } else {
        motor.follow(motors.get(0), motorConfig.inverted());
      }

      motors.add(motor);
    }

    this.data.appliedVolts = new double[data.numMotors];
    this.data.supplyCurrentAmps = new double[data.numMotors];
    this.data.statorCurrentAmps = new double[data.numMotors];
  }

  /**
   * Update the data of sim
   */
  @Override
  public void updateData() {
    double dt = RobotConfig.General.SUBSYSTEM_LOOP_TIME_S;

    TalonWrapper leader = motors.get(0);
    leader.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
    double motorVolts = leader.getSimState().getMotorVoltage();

    flywheelSim.setInputVoltage(motorVolts);
    flywheelSim.update(dt);

    AngularVelocity mechanismVelocity = flywheelSim.getAngularVelocity();
    mechanismPosition = mechanismPosition.plus(mechanismVelocity.times(Seconds.of(dt)));

    Angle rotorPosition = mechanismPosition.times(gearRatio);
    AngularVelocity rotorVelocity = mechanismVelocity.times(gearRatio);

    for (TalonWrapper motor : motors) {
      motor.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
      motor.getSimState().setRawRotorPosition(rotorPosition);
      motor.getSimState().setRotorVelocity(rotorVelocity);
    }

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
   * Sets velocity on the leader motor's onboard velocity PID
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
   * Sets voltage on the leader motor
   *
   * @param rollerVoltage The amount of volts to send
   */
  @Override
  public void setVoltage(double rollerVoltage) {
    motors.get(0).setVoltage(MiscUtils.voltageClamp(rollerVoltage));
  }

  /**
   * Sets the neutral mode on all motors
   *
   * @param idleMode kCoast or kBrake
   */
  @Override
  public void setMotorIdleMode(NeutralModeValue idleMode) {
    for (TalonWrapper motor : motors) {
      motor.setBrakeMode(idleMode);
    }
  }

  /**
   * Set the PID/FF values of a roller
   *
   * @param params A ControlConfig
   */
  @Override
  public void setParams(ControlConfig params) {
    motors.get(0).setParams(params);
  }
}
