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
import frc.robot.config.HoodConfig;
import frc.robot.config.HoodConfig.HoodStates;
import frc.robot.config.RollerConfigs.RollerStates;
import frc.robot.subsystems.hood.Hood;

public class HubAutoaim extends Command {
    HoodConfig.HoodStates targetState;

    public HubAutoaim() {
        // swerve is not required, this is on purpose
        addRequirements(Robot.hood, Robot.shooter);
    }

    @Override
    public void initialize() {
    }   

    @Override
    public void execute() {
        Pose2d robotPose = Robot.swerve.getPose();

        Logger.recordOutput("Autoaim/Active", true);

        Translation2d hubTarget = FieldConfig.getAllianceHubTarget();
        double distanceToHubMeters = robotPose.getTranslation().getDistance(hubTarget);

        Rotation2d angleToHub = hubTarget.minus(robotPose.getTranslation()).getAngle();
        Robot.swerve.lockHeading(angleToHub);

        Logger.recordOutput("Autoaim/HubTarget", new Pose2d(hubTarget, new Rotation2d()));
        Logger.recordOutput("Autoaim/TargetPose", new Pose2d(robotPose.getTranslation(), angleToHub));

        Angle hoodPos = Radians.of(AutoaimConfig.SCORING_LUTS.HOOD.get(distanceToHubMeters));
        Logger.recordOutput("Autoaim/HoodPosition", hoodPos);
        Robot.hood.setTargetPosition(hoodPos);

        AngularVelocity shooterVelocity = RadiansPerSecond.of(AutoaimConfig.SCORING_LUTS.SHOOTER.get(distanceToHubMeters))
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