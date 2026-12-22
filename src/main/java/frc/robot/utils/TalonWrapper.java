package frc.robot.utils;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.*;
import frc.robot.utils.MiscUtils.ControlConfig;

import static edu.wpi.first.units.Units.*;

import java.util.HashMap;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

/**
 * Wrapper for all Krakens on our robot
 */
public final class TalonWrapper {

  private final TalonFX motor;
  private TalonFXConfiguration cfg;

  private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0);
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0);
  private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0).withSlot(0);
  private final MotionMagicVelocityVoltage motionMagicVelRequest = new MotionMagicVelocityVoltage(0).withSlot(0);

  // Position wrapping state
  private boolean wrapEnabled = false;
  private double wrapMin = 0.0;
  private double wrapMax = 0.0;

  private int slot = 0;
  private HashMap<Integer, Double[]> lastParams = new HashMap<>();
  private GravityTypeValue lastGravityType = null;
  private double[] lastMotionMagicParams = null;
  private Double lastGearRatio = null;
  private Double lastSupplyCurrentLimit = null;
  private Double lastStatorCurrentLimit = null;
  private InvertedValue lastInverted = null;
  private NeutralModeValue lastNeutralMode = null;
  private Boolean lastContinuousWrap = null;

  private Supplier<Voltage> arbitraryFF = () -> Volts.of(0);

  private TalonWrapper(TalonFX motor) {
    this.motor = motor;
    this.cfg = new TalonFXConfiguration();
  }

  // ---- Factories ----

  /**
   * Creates a TalonWrapper on the rio CAN bus.
   *
   * @param id CAN device ID
   * @return new TalonWrapper
   */
  public static TalonWrapper of(int id) {
    return new TalonWrapper(new TalonFX(id));
  }

  /**
   * Creates a TalonWrapper on a named CAN bus (e.g. "canivore").
   *
   * @param id     CAN device ID
   * @param canbus CAN bus name
   * @return new TalonWrapper
   */
  public static TalonWrapper of(int id, String canbus) {
    return new TalonWrapper(new TalonFX(id, new CANBus(canbus)));
  }

  // ---- Accessors ----

  /**
   * Returns the raw TalonFX, for when you need something this wrapper doesn't
   * expose.
   *
   * @return underlying TalonFX device
   */
  public TalonFX getTalon() {
    return motor;
  }

  /**
   * Returns the simulation state object for this motor
   *
   * @return the TalonFXSimState for simulation hooks
   */
  public TalonFXSimState getSimState() {
    return motor.getSimState();
  }

  /**
   * Returns the currently active PID slot. This is the slot that will be used for
   * closed-loop control commands.
   * 
   * @return the currently active PID slot (0, 1, or 2)
   */
  public int getActiveSlot() {
    return this.slot;
  }

  /**
   * Returns the current config object. You can mutate this and call
   * {@link #apply()} to push
   * changes to hardware.
   *
   * @return current TalonFXConfiguration
   */
  public TalonFXConfiguration getConfig() {
    return cfg;
  }

  // ---- Telemetry ----

  /**
   * Returns the MECHANISM position in rotations. If position wrapping is enabled
   * via
   * {@link #setPositionWrapping}, the value is wrapped into the configured range.
   *
   * @return mechanism position in rotations
   */
  public Angle getPosition() {
    double p = motor.getPosition().getValueAsDouble();
    return Rotations.of(wrapEnabled ? wrap(p) : p);
  }

  /**
   * Returns the mechanism velocity.
   *
   * @return mechanism velocity in rotations per second
   */
  public AngularVelocity getVelocity() {
    return RotationsPerSecond.of(motor.getVelocity().getValueAsDouble());
  }

  /**
   * Returns the mechanism acceleration.
   *
   * @return mechanism acceleration in rotations per second squared
   */
  public AngularAcceleration getAcceleration() {
    return RotationsPerSecondPerSecond.of(motor.getAcceleration().getValueAsDouble());
  }

  /**
   * Returns the voltage the motor is actually seeing at its terminals.
   *
   * @return motor voltage in volts
   */
  public Voltage getAppliedVolts() {
    return Volts.of(motor.getMotorVoltage().getValueAsDouble());
  }

  /**
   * Returns the bus (supply) voltage coming into the controller.
   *
   * @return bus voltage in volts
   */
  public Voltage getBusVolts() {
    return Volts.of(motor.getSupplyVoltage().getValueAsDouble());
  }

  /**
   * Returns the supply current, which is the current drawn from the battery into
   * the controller.
   *
   * @return supply current in amps
   */
  public Current getCurrent() {
    return Amps.of(motor.getSupplyCurrent().getValueAsDouble());
  }

  /**
   * Returns the stator current, which flows through the motor windings and is
   * proportional to
   * torque output. Can exceed supply current significantly under load.
   *
   * @return stator current in amps
   */
  public Current getStatorCurrent() {
    return Amps.of(motor.getStatorCurrent().getValueAsDouble());
  }

  /**
   * Returns the device (controller board) temperature.
   *
   * @return device temperature in Celsius
   */
  public Temperature getTemperature() {
    return Celsius.of(motor.getDeviceTemp().getValueAsDouble());
  }

  /**
   * Returns the processor (MCU) temperature
   *
   * @return processor temperature in Celsius
   */
  public Temperature getProcessorTemperature() {
    return Celsius.of(motor.getProcessorTemp().getValueAsDouble());
  }

  /**
   * Returns the normalized duty cycle the controller is currently outputting,
   * regardless of which control mode is active.
   *
   * @return duty cycle in [-1, 1]
   */
  public double getDutyCycle() {
    return motor.getDutyCycle().getValueAsDouble();
  }

  /**
   * Returns the torque current (FOC q-axis current), which represents how hard
   * the motor is
   * actually pushing. Only meaningful when running in FOC mode.
   *
   * @return torque current in amps
   */
  public Current getTorqueCurrent() {
    return Amps.of(motor.getTorqueCurrent().getValueAsDouble());
  }

  /**
   * Returns the raw rotor position before the gear ratio is applied. Useful for
   * debugging when
   * a gear ratio is set via {@link #setGearRatio}.
   *
   * @return rotor position in rotations
   */
  public Angle getRotorPosition() {
    return Rotations.of(motor.getRotorPosition().getValueAsDouble());
  }

  /**
   * Returns the raw rotor velocity before the gear ratio is applied.
   *
   * @return rotor velocity in rotations per second
   */
  public AngularVelocity getRotorVelocity() {
    return RotationsPerSecond.of(motor.getRotorVelocity().getValueAsDouble());
  }

  /**
   * Checks whether the device is responding on the CAN bus.
   *
   * @return true if connected
   */
  public boolean isConnected() {
    return motor.isConnected();
  }

  /**
   * Checks whether supply current limiting is actively kicking in.
   *
   * @return true if the supply current limit is active
   */
  public boolean isSupplyCurrentLimiting() {
    return motor.getFault_SupplyCurrLimit().getValue();
  }

  /**
   * Checks whether stator current limiting is actively kicking in.
   *
   * @return true if the stator current limit is active
   */
  public boolean isStatorCurrentLimiting() {
    return motor.getFault_StatorCurrLimit().getValue();
  }

  // ---- Zeroing ----

  /**
   * Seeds the encoder with a known position. Accepts any WPILib {@link Angle}
   * unit and converts
   * to rotations internally, which is what Phoenix 6 expects.
   *
   * @param position the position to seed the encoder with
   */
  public void setPosition(Angle position) {
    motor.setPosition(position.in(Rotations));
  }

  public TalonWrapper setEnableFOC(Boolean enable) {
    dutyCycleRequest.EnableFOC = enable;
    velocityRequest.EnableFOC = enable;
    voltageRequest.EnableFOC = enable;
    positionRequest.EnableFOC = enable;
    motionMagicRequest.EnableFOC = enable;
    motionMagicVelRequest.EnableFOC = enable;

    return this;
  }

  // ---- Open-loop control ----

  /**
   * Sets the duty cycle output.
   *
   * @param dutyCycle normalized output in [-1, 1]
   */
  public void setDutyCycle(double dutyCycle) {
    motor.setControl(dutyCycleRequest.withOutput(dutyCycle));
  }

  /**
   * Sets the voltage output. Prefer this over duty cycle since it stays
   * consistent as battery
   * voltage drops.
   *
   * @param volts desired output voltage
   */
  public void setVoltage(double volts) {
    motor.setControl(voltageRequest.withOutput(volts));
  }

  // ---- Configuration ----

  /**
   * Sets the rotor-to-mechanism gear ratio. A ratio of 10 means 10 rotor turns
   * per mechanism
   * turn. Once set, {@link #getPosition} and {@link #getVelocity} return
   * mechanism-space values
   * automatically.
   *
   * @param ratio rotor turns per mechanism turn
   * @return this for chaining
   */
  public TalonWrapper setGearRatio(double ratio) {
    cfg.Feedback.SensorToMechanismRatio = ratio;

    if (lastGearRatio == null || lastGearRatio != ratio) {
      lastGearRatio = ratio;
      this.apply();
    }
    return this;
  }

  /**
   * Configures the motor to fuse a remote CANcoder with the internal rotor for
   * closed-loop
   * feedback, instead of using the rotor alone. This lets Motion Magic/position
   * control track the
   * absolute encoder directly (correcting for belt slip/backlash) without needing
   * to manually
   * seed the rotor position at startup. Overrides any ratio set by
   * {@link #setGearRatio}.
   *
   * <p>
   * The CANcoder must be publishing its position/velocity signals fast enough for
   * the Talon to
   * fuse them (see {@link RobotConfig.Optimizations#ESSENTIAL_CAN_REFRESH_HZ});
   * low-rate
   * "non-essential" update frequencies are not fast enough for fused feedback.
   *
   * @param canCoderId         CAN ID of the remote CANcoder
   * @param rotorToSensorRatio motor rotor turns per CANcoder turn (i.e. the
   *                           gearing between the
   *                           motor and the CANcoder, usually the same value
   *                           previously passed to
   *                           {@link #setGearRatio})
   * @return this for chaining
   */
  public TalonWrapper setFusedCANcoder(int canCoderId, double rotorToSensorRatio) {
    cfg.Feedback.FeedbackRemoteSensorID = canCoderId;
    cfg.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    cfg.Feedback.RotorToSensorRatio = rotorToSensorRatio;
    cfg.Feedback.SensorToMechanismRatio = 1.0;

    lastGearRatio = null;
    this.apply();
    return this;
  }

  /**
   * Enables supply current limiting (current drawn from the battery).
   *
   * @param limitAmps supply current limit in amps
   * @return this for chaining
   */
  public TalonWrapper setSupplyCurrentLimit(double limitAmps) {
    cfg.CurrentLimits.SupplyCurrentLimit = limitAmps;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;

    if (lastSupplyCurrentLimit == null || lastSupplyCurrentLimit != limitAmps) {
      lastSupplyCurrentLimit = limitAmps;
      this.apply();
    }
    return this;
  }

  /**
   * Enables stator current limiting (this is different from supply current
   * limiting, which is the current drawn from the battery)
   *
   * @param limitAmps stator current limit in amps
   * @return this for chaining
   */
  public TalonWrapper setStatorCurrentLimit(double limitAmps) {
    cfg.CurrentLimits.StatorCurrentLimit = limitAmps;
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;

    if (lastStatorCurrentLimit == null || lastStatorCurrentLimit != limitAmps) {
      lastStatorCurrentLimit = limitAmps;
      this.apply();
    }
    return this;
  }

  /**
   * Wraps the output of {@link #getPosition} into [min, max). Useful for
   * continuous rotation
   * mechanisms like swerve turn motors.
   *
   * @param min minimum of the wrap range
   * @param max maximum of the wrap range
   * @return this for chaining
   */
  public TalonWrapper setPositionWrapping(double min, double max) {
    this.wrapEnabled = true;
    this.wrapMin = Math.min(min, max);
    this.wrapMax = Math.max(min, max);
    return this;
  }

  /**
   * Sets motor output inversion.
   *
   * @param inverted true to invert
   * @return this for chaining
   */
  public TalonWrapper setInverted(boolean inverted) {
    InvertedValue invertedValue = inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    cfg.MotorOutput.Inverted = invertedValue;

    if (lastInverted == null || !lastInverted.equals(invertedValue)) {
      lastInverted = invertedValue;
      this.apply();
    }
    return this;
  }

  /**
   * Sets the neutral (idle) mode.
   *
   * @param neutralModeValue brake or coast
   * @return this for chaining
   */
  public TalonWrapper setBrakeMode(NeutralModeValue neutralModeValue) {
    cfg.MotorOutput.NeutralMode = neutralModeValue;

    if (lastNeutralMode == null || !lastNeutralMode.equals(neutralModeValue)) {
      lastNeutralMode = neutralModeValue;
      this.apply();
    }
    return this;
  }

  /**
   * Enables continuous wrap for position closed-loop control, so the motor
   * controller always takes the shortest path to a commanded position instead
   * of un-wrapping
   *
   * @param enable true to enable continuous wrap
   * @return this for chaining
   */
  public TalonWrapper setContinuousWrap(boolean enable) {
    cfg.ClosedLoopGeneral.ContinuousWrap = enable;

    if (lastContinuousWrap == null || lastContinuousWrap != enable) {
      lastContinuousWrap = enable;
      this.apply();
    }
    return this;
  }

  /**
   * Makes this motor follow a leader, spinning in the same direction.
   *
   * @param leader the motor to follow
   * @return this for chaining
   */
  public TalonWrapper follow(TalonWrapper leader) {
    motor.setControl(new Follower(leader.getTalon().getDeviceID(), MotorAlignmentValue.Aligned));
    return this;
  }

  /**
   * Makes this motor follow a leader. Pass invert=true if the two motors spin in
   * opposite
   * directions mechanically.
   *
   * @param leader the motor to follow
   * @param invert true to spin opposite to the leader
   * @return this for chaining
   */
  public TalonWrapper follow(TalonWrapper leader, boolean invert) {
    motor.setControl(new Follower(leader.getTalon().getDeviceID(),
        invert ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
    return this;
  }

  /**
   * Pushes the accumulated config to the motor controller. Logs an error on
   * failure.
   */
  public void apply() {
    apply(cfg);
  }

  /**
   * Pushes a specific config to the motor controller and stores it as the current
   * config. Logs
   * an error on failure.
   *
   * @param config the configuration to apply
   */
  public void apply(TalonFXConfiguration config) {
    this.cfg = config;
    StatusCode code = motor.getConfigurator().apply(config);
    if (code == StatusCode.OK)
      return;
    Logger.recordOutput("Errors/TalonConfig-" + motor.getDeviceID(), code.toString());
  }

  // ---- Closed-loop control ----

  public TalonWrapper setArbitraryFF(Voltage volts) {
    this.arbitraryFF = () -> volts;
    return this;
  }

  public TalonWrapper setArbitraryFF(Supplier<Voltage> voltsSupplier) {
    this.arbitraryFF = voltsSupplier;
    return this;
  }

  /**
   * Commands the motor controller to run positional PID tracking.
   *
   * @param targetPosition target position
   */
  public void setPositionPID(Angle targetPosition) {
    motor.setControl(positionRequest
        .withPosition(targetPosition.in(Rotations))
        .withSlot(this.slot)
        .withFeedForward(arbitraryFF.get()));
  }

  /**
   * Commands the motor controller to run closed-loop velocity tracking
   *
   * @param targetVelocity target speed
   */
  public void setVelocityPID(AngularVelocity targetVelocity) {
    motor.setControl(velocityRequest
        .withVelocity(targetVelocity)
        .withSlot(this.slot)
        .withFeedForward(arbitraryFF.get()));
  }

  /**
   * Commands the motor controller to run Motion Magic profiled velocity tracking
   *
   * @param targetVelocity target speed
   * @param maxAccel       maximum acceleration
   */
  public void setVelocityMotionMagic(AngularVelocity targetVelocity, AngularAcceleration maxAccel) {
    motor.setControl(motionMagicVelRequest
        .withVelocity(targetVelocity)
        .withAcceleration(maxAccel)
        .withSlot(this.slot)
        .withFeedForward(arbitraryFF.get()));
  }

  /**
   * Commands the motor controller to run Motion Magic profiled tracking.
   *
   * @param targetPosition target position
   */
  public void setPositionMotionMagic(Angle targetPosition) {
    motor.setControl(motionMagicRequest
        .withPosition(targetPosition.in(Rotations))
        .withSlot(this.slot)
        .withFeedForward(arbitraryFF.get()));
  }

  // ---- Configuration ----

  /**
   * Sets the gravity compensation type for all slots. This is used with
   * the kG parameter to determine how gravity compensation is applied in the
   * control loop.
   * 
   * @param gravityType the gravity compensation type to use (e.g.,
   *                    GravityTypeValue.Linear, GravityTypeValue.Cosine)
   * @return this for chaining
   * 
   *         note: you can technically have different gravity FF types for
   *         different slots, but
   *         usually there's going to be no need to do that (we can change later
   *         if needed)
   */
  public TalonWrapper setGravityCompType(GravityTypeValue gravityType) {
    cfg.Slot0.GravityType = gravityType;
    cfg.Slot1.GravityType = gravityType;
    cfg.Slot2.GravityType = gravityType;

    if (lastGravityType == null || !lastGravityType.equals(gravityType)) {
      lastGravityType = gravityType;
      this.apply(); // if we apply every loop the krakens make this annoying sound repeatedly
    }

    return this;
  }

  /**
   * Sets the Slot 0, 1, or 2 PID/FF coefficients on the motor controller
   * firmware.
   *
   * @param slot   slot number (0, 1 or 2)
   * @param params ControlConfig with PID/FF gains
   * @return this for chaining
   */
  public TalonWrapper setParams(ControlConfig params, int slot) {

    switch (slot) {
      case 0:
        cfg.Slot0.kP = params.kP;
        cfg.Slot0.kI = params.kI;
        cfg.Slot0.kD = params.kD;
        cfg.Slot0.kV = params.kV;
        cfg.Slot0.kA = params.kA;
        cfg.Slot0.kS = params.kS;
        cfg.Slot0.kG = params.kG;
        break;
      case 1:
        cfg.Slot1.kP = params.kP;
        cfg.Slot1.kI = params.kI;
        cfg.Slot1.kD = params.kD;
        cfg.Slot1.kV = params.kV;
        cfg.Slot1.kA = params.kA;
        cfg.Slot1.kS = params.kS;
        break;
      case 2:
        cfg.Slot2.kP = params.kP;
        cfg.Slot2.kI = params.kI;
        cfg.Slot2.kD = params.kD;
        cfg.Slot2.kV = params.kV;
        cfg.Slot2.kA = params.kA;
        cfg.Slot2.kS = params.kS;
        break;
    }

    Double[] newParameters = { params.kP, params.kI, params.kD, params.kV, params.kA, params.kS, params.kG };
    if (!java.util.Arrays.equals(lastParams.get(slot), newParameters)) {
      lastParams.put(slot, newParameters);
      this.apply();
    }
    return this;
  }

  /**
   * Sets the Slot 0 PID coefficients on the motor controller firmware.
   *
   * @param params ControlConfig with PID/FF params
   * @return this for chaining
   */
  public TalonWrapper setParams(ControlConfig params) {

    cfg.Slot0.kP = params.kP;
    cfg.Slot0.kI = params.kI;
    cfg.Slot0.kD = params.kD;
    cfg.Slot0.kV = params.kV;
    cfg.Slot0.kA = params.kA;
    cfg.Slot0.kS = params.kS;
    cfg.Slot0.kG = params.kG;

    Double[] newParameters = { params.kP, params.kI, params.kD, params.kV, params.kA, params.kS, params.kG };
    if (!java.util.Arrays.equals(lastParams.get(0), newParameters)) {
      lastParams.put(0, newParameters);
      this.apply();
    }
    return this;
  }

  public TalonWrapper setSlot(int slot) {
    this.slot = slot;
    return this;
  }

  /**
   * Sets the profile parameters for Motion Magic control paths.
   *
   * @param maxVelocity     maximum allowed mechanism-space cruising speed
   * @param maxAcceleration maximum allowed mechanism-space acceleration rate
   * @return this for chaining
   */
  public TalonWrapper configureMotionMagic(AngularVelocity maxVelocity, AngularAcceleration maxAcceleration) {
    cfg.MotionMagic.MotionMagicCruiseVelocity = maxVelocity.in(RotationsPerSecond);
    cfg.MotionMagic.MotionMagicAcceleration = maxAcceleration.in(RotationsPerSecondPerSecond);

    double[] newMotionMagicParams = { cfg.MotionMagic.MotionMagicCruiseVelocity,
        cfg.MotionMagic.MotionMagicAcceleration };
    if (!java.util.Arrays.equals(lastMotionMagicParams, newMotionMagicParams)) {
      lastMotionMagicParams = newMotionMagicParams;
      this.apply();
    }
    return this;
  }

  // ---- Internal helpers ----

  private double wrap(double value) {
    return MathUtil.inputModulus(value, wrapMin, wrapMax);
  }
}