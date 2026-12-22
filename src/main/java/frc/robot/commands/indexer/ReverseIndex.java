package frc.robot.commands.indexer;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.RollerConfigs.RollerStates;

public class ReverseIndex extends Command {
  public ReverseIndex() {
    addRequirements(Robot.rollerFloor, Robot.upperIndexerRoller);
  }

  @Override
  public void initialize() {
    Robot.rollerFloor.setState(RollerStates.ROLLER_FLOOR_REVERSE);
    Robot.upperIndexerRoller.setState(RollerStates.UPPER_INDEX_REVERSE);
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    Robot.rollerFloor.setState(RollerStates.STOP);
    Robot.upperIndexerRoller.setState(RollerStates.STOP);
  }
}
