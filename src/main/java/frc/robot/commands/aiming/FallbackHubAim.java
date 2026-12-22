package frc.robot.commands.aiming;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.HoodConfig.HoodStates;
import frc.robot.config.RollerConfigs.RollerStates;

public class FallbackHubAim extends Command {
    HoodStates targetState;

    public FallbackHubAim() {
        addRequirements(Robot.hood, Robot.shooter);
    }

    @Override
    public void initialize() {
        Robot.hood.setState(HoodStates.FALLBACK_HUB_SHOT);
        Robot.shooter.setState(RollerStates.FALLBACK_HUB_SHOT);
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        Robot.hood.setState(HoodStates.STOW);
        Robot.shooter.setState(RollerStates.IDLE);
    }
}