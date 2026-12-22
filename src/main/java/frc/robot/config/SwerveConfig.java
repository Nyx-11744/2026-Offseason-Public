package frc.robot.config;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.*;
import frc.robot.utils.MiscUtils;
import java.util.Map;

/**
 * All configs for the swerve subsystem and individual swerve modules
 */
public final class SwerveConfig {

  private SwerveConfig() {
  }

  public static final class Control {
    public static final MiscUtils.ControlConfigBuilder MODULE_DRIVE_CONFIG = new MiscUtils.ControlConfigBuilder()
        .kP(1.0, 1)
        .kI(0, 0)
        .kD(0, 0)
        .kS(0.17, 0.17)
        .kV(0.65, 2.41);

    public static final MiscUtils.ControlConfigBuilder MODULE_TURN_CONFIG = new MiscUtils.ControlConfigBuilder()
        .kP(35, 70)
        .kI(5, 0)
        .kD(0.00, 0.0)
        .kS(0.17, 0)
        .kV(0, 0);

    public static final double[] TRANSLATE_PID = new double[] { 3.5, 0, 0.2 };
    public static final double[] ROTATE_PID = new double[] { 5, 0.1, 0.3 };

    public static final double TRANSLATE_I_RANGE = 0.3;
    public static final double ROTATE_I_RANGE = 0.1;

    public static final LinearVelocity MAX_VELOCITY = MetersPerSecond.of(4.3);
    public static final LinearAcceleration MAX_ACCEL = MetersPerSecondPerSecond.of(3.3);

    public static final AngularVelocity MAX_ANGULAR_VELOCITY = RadiansPerSecond.of(11);
    public static final AngularAcceleration MAX_ANGULAR_ACCEL = RadiansPerSecondPerSecond.of(9.0);
  }

  public static final class Motor {
    public static final double DRIVE_GEARING = 6.03;
    public static final double TURN_GEARING = 26.09;

    public static final boolean[] DRIVE_INVERTED = { false, false, false, true };
    public static final boolean[] TURN_INVERTED = { false, false, false, false };

    public static final Current DRIVE_STATOR_CURRENT_LIMIT = Amps.of(60);
    public static final Current DRIVE_SUPPLY_CURRENT_LIMIT = Amps.of(40);
    public static final Current TURN_SUPPLY_CURRENT_LIMIT = Amps.of(40);
    public static final Current TURN_STATOR_CURRENT_LIMIT = Amps.of(40);
  }

  public static final class Drivetrain {
    public static final Distance WHEEL_DIAMETER = Inches.of(4);
    // Distance between right and left wheels
    public static final Distance TRACK_WIDTH = Inches.of(26);
    // Distance between front and back wheels
    public static final Distance WHEEL_BASE = Inches.of(26);
    public static final SwerveDriveKinematics DRIVE_KINEMATICS = new SwerveDriveKinematics(
        new Translation2d(WHEEL_BASE.div(2), TRACK_WIDTH.div(2)), // front
        // left
        new Translation2d(WHEEL_BASE.div(2), TRACK_WIDTH.div(-2)), // front right
        new Translation2d(WHEEL_BASE.div(-2), TRACK_WIDTH.div(2)), // back left
        new Translation2d(WHEEL_BASE.div(-2), TRACK_WIDTH.div(-2))); // back right
    public static final Map<Integer, String> MODULE_NAMES = Map.of(0, "0 (FL)", 1, "1 (FR)", 2, "2 (BL)", 3, "3 (BR)");

    // Moment of inertia for simulation (kg*m^2)
    public static final double TRANSLATE_MOI = 0.025;
    public static final double ROTATE_MOI = 0.004;
  }

  public static final class PoseEstimator {
    public static final Pose2d INITIAL_POSE = new Pose2d(new Translation2d(5.773, 3.963), Rotation2d.fromDegrees(0));

    public static final Vector<N3> STATE_STD_DEVS = VecBuilder.fill(0.045, 0.045, 0.004);
    public static final Vector<N3> VISION_STD_DEVS = VecBuilder.fill(1e-6, 1e-6, 1e-6);
  }
}
