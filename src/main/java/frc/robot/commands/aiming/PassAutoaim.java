package frc.robot.commands.aiming;

import static edu.wpi.first.units.Units.*;
import edu.wpi.first.units.measure.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.AutoaimConfig;
import frc.robot.config.FieldConfig;
import frc.robot.config.HoodConfig.HoodStates;
import frc.robot.config.RollerConfigs.RollerStates;

public class PassAutoaim extends Command {

    public PassAutoaim() {
        // swerve is not required, this is on purpose
        addRequirements(Robot.hood, Robot.shooter);
    }

    @Override
    public void initialize() {
        Robot.hood.setState(HoodStates.PASS);
    }

    @Override
    public void execute() {
        Logger.recordOutput("Autoaim/Active", true);

        Pose2d robotPose = Robot.swerve.getPose();
        Translation2d passTarget = FieldConfig.getCloserPassTarget(robotPose.getTranslation());
        double distanceToPassTargetMeters = robotPose.getTranslation().getDistance(passTarget);

        Rotation2d angleToPassTarget = passTarget.minus(robotPose.getTranslation()).getAngle();
        Robot.swerve.lockHeading(angleToPassTarget);

        AngularVelocity shooterVelocity = RadiansPerSecond.of(AutoaimConfig.PASS_LUTS.SHOOTER.get(distanceToPassTargetMeters))
                                                          .times(AutoaimConfig.getShooterVelocityScale());
        Logger.recordOutput("Autoaim/ShooterVelocity", shooterVelocity);
        Robot.shooter.setTargetVelocity(shooterVelocity);
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        Logger.recordOutput("Autoaim/Active", false);

        Robot.swerve.unlockHeading();
        Robot.hood.setState(HoodStates.STOW);
        Robot.shooter.setState(RollerStates.IDLE);
    }
}