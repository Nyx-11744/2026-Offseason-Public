package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.LEDConfig.Range;
import frc.robot.config.LEDConfig.State;

public class SetLEDState extends Command {
  private final Range range;
  private final State state;

  public SetLEDState(State state) {
    this(Range.ALL, state);
  }

  public SetLEDState(Range range, State state) {
    this.range = range;
    this.state = state;
    addRequirements(Robot.led);
  }

  @Override
  public void initialize() {
    Robot.led.setState(range, state);
  }

  @Override
  public boolean isFinished() {
    return true;
  }

  @Override
  public boolean runsWhenDisabled() {
    return true;
  }
}
