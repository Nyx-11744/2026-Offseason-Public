package frc.robot.commands.intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.IntakeConfig.IntakeStates;

public class TogglePivot extends Command {
    private IntakeStates targetState;

    public TogglePivot() {
        addRequirements(Robot.intakePivot);
    }

    @Override
    public void initialize() {
        
        this.targetState = Robot.intakePivot.getState() == IntakeStates.DEPLOYED ? IntakeStates.STOW : IntakeStates.DEPLOYED;
        Robot.intakePivot.setState(this.targetState);
    }

    @Override
    public boolean isFinished() {
        //return Robot.intakePivot.isStableState();
        return true;
    }
}
