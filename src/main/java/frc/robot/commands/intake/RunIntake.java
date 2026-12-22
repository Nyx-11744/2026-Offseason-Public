package frc.robot.commands.intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.IntakeConfig.IntakeStates;
import frc.robot.config.RollerConfigs.RollerStates;

// NOTE: we might have to consider letting the intake fully deploy before the roller starts, but we'll see during testing

public class RunIntake extends Command {
    public RunIntake() {
        addRequirements(Robot.intakeRoller, Robot.intakePivot);
    }

    @Override
    public void initialize() {
        if (Robot.intakePivot.getState() != IntakeStates.DEPLOYED){
            Robot.intakePivot.setState(IntakeStates.DEPLOYED);
        }
        Robot.intakeRoller.setState(RollerStates.INTAKE);
    }

    @Override
    public void execute() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        Robot.intakeRoller.setState(RollerStates.STOP); // leave the pivot down on purpose
    }
}
