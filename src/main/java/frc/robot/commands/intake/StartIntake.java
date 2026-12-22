package frc.robot.commands.intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.RollerConfigs.RollerStates;

public class StartIntake extends Command {
    public StartIntake() {
        addRequirements(Robot.intakeRoller, Robot.intakePivot);
    }

    @Override
    public void initialize() {
        Robot.intakeRoller.setState(RollerStates.INTAKE);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
