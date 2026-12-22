package frc.robot.commands.aiming;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.HoodConfig.HoodStates;
import frc.robot.config.RollerConfigs.RollerStates;

public class FallbackPass extends Command {

    public FallbackPass() {
        // swerve is not required, this is on purpose
        addRequirements(Robot.hood, Robot.shooter);
    }

    @Override
    public void initialize() {
        Robot.hood.setState(HoodStates.PASS);
        Robot.shooter.setState(RollerStates.FALLBACK_PASS_SHOT);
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