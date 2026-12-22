package frc.robot.commands.swerve;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.RobotConfig.Accuracy;
import frc.robot.utils.MiscUtils;

public class DriveToPose extends Command {
  Pose2d desiredPose;

  public DriveToPose(Pose2d desiredPose) {
    this.desiredPose = desiredPose;
  }

  @Override
  public void initialize() {
    addRequirements(Robot.swerve);
  }

  @Override
  public void execute() {
    Robot.swerve.driveToPose(desiredPose);
  }

  @Override
  public boolean isFinished() {
    Pose2d pose = Robot.swerve.getPose();

    if (MiscUtils.withinMargin(
            Accuracy.Swerve.TRANSLATE_TOLERANCE.in(Meters), desiredPose.getX(), pose.getX())
        && MiscUtils.withinMargin(
            Accuracy.Swerve.TRANSLATE_TOLERANCE.in(Meters), desiredPose.getY(), pose.getY())
        && MiscUtils.withinMargin(
            Accuracy.Swerve.ROTATION_TOLERANCE.in(Radians),
            desiredPose.getRotation().getRadians(),
            pose.getRotation().getRadians())) {
      return true;
    }

    return false;
  }

  @Override
  public void end(boolean interrupted) {
    Robot.swerve.stopModules();
  }
}
