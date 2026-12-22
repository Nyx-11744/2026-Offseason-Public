package frc.robot.commands.intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.IntakeConfig.IntakeStates;

public class StowIntake extends Command {
    public StowIntake() {
        addRequirements(Robot.intakePivot);
    }

    @Override
    public void initialize() {
        Robot.intakePivot.setState(IntakeStates.STOW);
    }

    @Override
    public boolean isFinished() {
        //return Robot.intakePivot.isStableState();
        return true;
    }
}
