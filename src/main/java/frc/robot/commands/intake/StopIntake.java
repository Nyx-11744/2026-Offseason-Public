package frc.robot.commands.intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.RollerConfigs.RollerStates;

public class StopIntake extends Command {
    public StopIntake() {
        addRequirements(Robot.intakeRoller, Robot.intakePivot);
    }

    @Override
    public void initialize() {
        Robot.intakeRoller.setState(RollerStates.STOP);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
