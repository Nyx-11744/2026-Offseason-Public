package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.HoodConfig.HoodStates;
import frc.robot.config.IntakeConfig.IntakeStates;
import frc.robot.config.RollerConfigs.RollerStates;

public class FullReset extends Command {

    public FullReset() {
        addRequirements(Robot.rollerFloor, Robot.upperIndexerRoller, Robot.hood, Robot.intakeRoller, Robot.shooter, Robot.intakePivot);
    }

    @Override
    public void initialize() {
        Robot.rollerFloor.setState(RollerStates.STOP);
        Robot.upperIndexerRoller.setState(RollerStates.STOP);
        Robot.hood.setState(HoodStates.STOW);
        Robot.intakeRoller.setState(RollerStates.STOP);
        Robot.shooter.setState(RollerStates.IDLE);
        Robot.intakePivot.setState(IntakeStates.STOW);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
