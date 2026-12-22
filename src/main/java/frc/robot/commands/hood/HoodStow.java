package frc.robot.commands.hood;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.HoodConfig.HoodStates;

public class HoodStow extends Command {
    HoodStates targetState;

    public HoodStow() {
        addRequirements(Robot.hood);
    }

    @Override
    public void execute() {
        Robot.hood.setState(HoodStates.STOW);
    }

    @Override
    public boolean isFinished() {
        return Robot.hood.isStableState();
    }
}