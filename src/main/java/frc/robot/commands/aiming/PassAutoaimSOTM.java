package frc.robot.commands.aiming;

import static edu.wpi.first.units.Units.*;
import edu.wpi.first.units.measure.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.AutoaimConfig;
import frc.robot.config.FieldConfig;
import frc.robot.config.HoodConfig.HoodStates;
import frc.robot.config.RollerConfigs.RollerStates;

public class PassAutoaimSOTM extends Command {
    public PassAutoaimSOTM() {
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
        Translation2d robotTranslation = robotPose.getTranslation();
        Translation2d passTarget = FieldConfig.getCloserPassTarget(robotPose.getTranslation());
        ChassisSpeeds fieldSpeeds = Robot.swerve.getFieldRelativeChassisSpeeds(); 
        double vx = fieldSpeeds.vxMetersPerSecond;
        double vy = fieldSpeeds.vyMetersPerSecond;
        double actualDistance = robotTranslation.getDistance(passTarget);

        double guessedToF = AutoaimConfig.SCORING_LUTS.TOF.get(actualDistance);
        Translation2d virtualTarget = passTarget.minus(new Translation2d(vx * guessedToF, vy * guessedToF));
        double virtualTargetDistance = robotTranslation.getDistance(virtualTarget);
        Rotation2d angleToVirtualTarget = virtualTarget.minus(robotTranslation).getAngle();

        Robot.swerve.lockHeading(angleToVirtualTarget);

        AngularVelocity shooterVelocity = RadiansPerSecond.of(AutoaimConfig.PASS_LUTS.SHOOTER.get(virtualTargetDistance))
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
        Robot.swerve.unlockHeading();
        Robot.hood.setState(HoodStates.STOW);
        Robot.shooter.setState(RollerStates.IDLE);
    }
}
