package frc.robot.commands.swerve;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;

public class XStanceToggle extends Command {

  @Override
  public void initialize() {
    Robot.swerve.setXStance(!Robot.swerve.getXStance());
  }

  @Override
  public boolean isFinished() {
    return true;
  }
}
