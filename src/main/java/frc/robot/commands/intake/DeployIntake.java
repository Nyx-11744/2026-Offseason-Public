package frc.robot.commands.intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.IntakeConfig.IntakeStates;

public class DeployIntake extends Command {
    public DeployIntake() {
        addRequirements(Robot.intakePivot);
    }

    @Override
    public void initialize() {
        Robot.intakePivot.setState(IntakeStates.DEPLOYED);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
