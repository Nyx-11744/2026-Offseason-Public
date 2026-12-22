package frc.robot.subsystems.leds;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.config.LEDConfig.Range;
import frc.robot.config.LEDConfig.State;
import frc.robot.config.RobotConfig.RobotType;
import frc.robot.subsystems.leds.LEDIO.LEDData;
import frc.robot.subsystems.leds.real.LEDReal;
import frc.robot.subsystems.leds.sim.LEDSim;
import frc.robot.utils.LoggedTracer;
import frc.robot.utils.MiscUtils;

/**
 * Subsystem for controlling the robot's LED lights using a CANdle.
 */
public class LED extends SubsystemBase {

  private final LEDIO io;
  private final LEDDataAutoLogged data = new LEDDataAutoLogged();

  private Range lastRange = Range.ALL;
  private State lastState = State.OFF;
  private boolean animationActive = false;

  public LED() {
    if (MiscUtils.getRobotType() == RobotType.REAL) {
      io = new LEDReal(data);
    } else {
      io = new LEDSim(data);
    }

    io.clearAnimations();
    io.setControl(State.OFF.request(Range.ALL));
  }

  // Getters ///////////////////////////////////////////////////////////

  public State getState() {return lastState;}
  public Range getRange() {return lastRange;}
  public LEDData getData() {return data;}

  // Setters ///////////////////////////////////////////////////////////

  /** Defualt is all */
  public void setState(State state) {
    setState(Range.ALL, state);
  }

  public void setState(Range range, State state) {
    // I think SolidColor wont override an active CANdle animation unless animations are cleared first
    if (!state.isAnimation() && animationActive) {
      io.clearAnimations();
      animationActive = false;
    } else if (state.isAnimation()) {
      animationActive = true;
    }

    io.setControl(state.request(range));
    lastRange = range;
    lastState = state;
  }

  public void clear() {
    io.clearAnimations();
    animationActive = false;
    io.setControl(State.OFF.request(Range.ALL));
    lastRange = Range.ALL;
    lastState = State.OFF;
  }

  // Logging & Periodic ////////////////////////////////////////////////

  public void logData() {
    Logger.processInputs("LED", data);

    Logger.recordOutput("LED/State", lastState.name());
    Logger.recordOutput("LED/Range", lastRange.start() + "-" + lastRange.end());
    Logger.recordOutput("LED/Connected", data.connected);
    Logger.recordOutput("LED/SupplyVoltage", data.supplyVoltage);
    Logger.recordOutput("LED/DeviceTempCelsius", data.deviceTempCelsius);
    Logger.recordOutput("LED/FiveVRailVoltage", data.fiveVRailVoltage);
    Logger.recordOutput("LED/OutputCurrent", data.outputCurrent);
    Logger.recordOutput("LED/FaultField", data.faultField);
    Logger.recordOutput("LED/StickyFaultField", data.stickyFaultField);
    Logger.recordOutput("LED/ConfigStatus", data.configStatus);
    Logger.recordOutput(
        "LED/currentCommand",
        this.getCurrentCommand() == null ? "None" : this.getCurrentCommand().getName());
  }

  @Override
  public void periodic() {
    io.updateData();
    logData();
    LoggedTracer.record("LED");
  }
}
