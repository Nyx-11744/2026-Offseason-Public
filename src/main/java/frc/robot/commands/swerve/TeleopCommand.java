package frc.robot.commands.swerve;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.config.RobotConfig.Input;
import frc.robot.config.RobotConfig;
import frc.robot.config.SwerveConfig;
import frc.robot.utils.MiscUtils;
import java.util.function.DoubleSupplier;
import frc.robot.utils.TunableInput;

/**
 * Default driver control for the swerve. Shapes joystick inputs and supports robot-relative mode
 * when requested.
 */
public class TeleopCommand extends Command {
  private final DoubleSupplier xSupplier;
  private final DoubleSupplier ySupplier;
  private final DoubleSupplier turnSupplier;

  public static TunableInput<Double> translateExpo = TunableInput.number("Swerve/TranslateExpo", RobotConfig.Input.TRANSLATE_EXPO);
  public static TunableInput<Double> rotateExpo = TunableInput.number("Swerve/RotateExpo", RobotConfig.Input.ROTATE_EXPO);

  // private final BooleanSupplier slowModeSupplier;

  public TeleopCommand(
      DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier turnSupplier) {
    this.xSupplier = xSupplier;
    this.ySupplier = ySupplier;
    this.turnSupplier = turnSupplier;
    addRequirements(Robot.swerve);
  }

  @Override
  public void execute() {
    // controller x and y is "field relative" we have to make it "driver relative"
    // (basically x is y and y is x)
    // turn is also flipped
    double xInput = applyExpo(ySupplier.getAsDouble(), translateExpo.get());
    double yInput = applyExpo(xSupplier.getAsDouble(), translateExpo.get());
    double omegaInput = applyExpo(-turnSupplier.getAsDouble(), Input.ROTATE_EXPO);

    double magnitude = Math.hypot(xInput, yInput);
    if (magnitude > 1.0) {
      xInput /= magnitude;
      yInput /= magnitude;
    }

    double teleopMult = Robot.swerve.getTeleopMult();
    double vx = xInput * SwerveConfig.Control.MAX_VELOCITY.in(MetersPerSecond) * teleopMult;
    double vy = yInput * SwerveConfig.Control.MAX_VELOCITY.in(MetersPerSecond) * teleopMult;
    double omega = omegaInput * SwerveConfig.Control.MAX_ANGULAR_VELOCITY.in(RadiansPerSecond) * teleopMult;

    vx = MiscUtils.isBlueAlliance() ? -vx : vx;
    vy = MiscUtils.isBlueAlliance() ? -vy : vy;

    ChassisSpeeds speeds =
        ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, Robot.swerve.getPose().getRotation());

    Robot.swerve.driveFieldRelative(speeds);
  }

  @Override
  public void end(boolean interrupted) {
    Robot.swerve.driveFieldRelative(new ChassisSpeeds());
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  private static double applyExpo(double value, double exponent) {
    double limited = MathUtil.clamp(value, -1.0, 1.0);
    double magnitude = Math.pow(Math.abs(limited), exponent);
    return Math.copySign(magnitude, limited);
  }
}
