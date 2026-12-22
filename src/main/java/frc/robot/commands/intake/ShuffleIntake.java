package frc.robot.commands.intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.IntakeConfig.IntakeSpec;
import frc.robot.config.IntakeConfig.IntakeStates;
import frc.robot.config.RollerConfigs.RollerStates;

public class ShuffleIntake extends Command {
    private long lastStateChangeMillis = 0;

    public ShuffleIntake() {
        addRequirements(Robot.intakePivot, Robot.intakeRoller);
    }

    @Override
    public void initialize() {
        Robot.intakeRoller.setState(RollerStates.INTAKE_ROLLER_SHUFFLE);
    }

    @Override
    public void execute() {
        long diff = System.currentTimeMillis() - lastStateChangeMillis;
        if (diff > IntakeSpec.SHUFFLE_INTERVAL * 1000) {
            Robot.intakePivot.setState(Robot.intakePivot.getState() == IntakeStates.DEPLOYED ? IntakeStates.SHUFFLE_HIGH
                    : IntakeStates.DEPLOYED);
            lastStateChangeMillis = System.currentTimeMillis();
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        Robot.intakePivot.setState(IntakeStates.DEPLOYED);
        Robot.intakeRoller.setState(RollerStates.STOP);
    }
}
