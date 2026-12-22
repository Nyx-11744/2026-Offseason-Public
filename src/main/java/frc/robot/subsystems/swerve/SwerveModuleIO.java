package frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.*;
import frc.robot.utils.MiscUtils.ControlConfig;

import org.littletonrobotics.junction.AutoLog;

enum SwerveModuleType {
  SIM,
  TALON
}

/**
 * IO interface for swerve modules. Implementations provide motor, encoder, and
 * control bindings for a single module.
 */
public interface SwerveModuleIO {

  /** Container for all swerve module sensor data and state information. */
  @AutoLog
  public class SwerveModuleData {
    public int index = -1;

    public Distance drivePosition = Meters.of(0);
    public LinearVelocity driveVelocity = MetersPerSecond.of(0);
    public LinearAcceleration driveAcceleration = MetersPerSecondPerSecond.of(0);
    public double driveDesiredVolts = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;
    public double driveTempCelcius = 0.0;

    public Angle turnPosition = Degrees.of(0);
    public Angle absoluteEncoderPosition = Degrees.of(0);
    public AngularVelocity turnVelocityRadPerSec = RadiansPerSecond.of(0.0);
    public double turnDesiredVolts = 0.0;
    public double turnAppliedVolts = 0.0;
    public double turnCurrentAmps = 0.0;
    public double turnTempCelcius = 0.0;

    public double[] odometryDrivePositionsMeters = new double[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  /**
   * Runs the drive motor at the specified voltage.
   *
   * @param volts Voltage to apply (-12 to 12)
   */
  public void setDriveVoltage(double volts);

  /**
   * Runs the turn motor at the specified voltage.
   *
   * @param volts Voltage to apply (-12 to 12)
   */
  public void setTurnVoltage(double volts);

  /**
   * Runs the drive motor at the specified velocity
   *
   * @param velocity Target linear wheel velocity
   */
  public void setDriveVelocity(LinearVelocity velocity);

  /**
   * Runs the turn motor to the specified position
   *
   * @param position Target angle
   * @param withinMargin Whether the position is within the tolerance margin
   */
  public void setTurnPosition(Angle position, boolean withinMargin);

  /**
   * Enables or disables brake mode on the drive motor.
   *
   * @param enable True for brake mode, false for coast mode
   */
  public void setDriveBrakeMode(boolean enable);

  /**
   * Enables or disables brake mode on the turn motor.
   *
   * @param enable True for brake mode, false for coast mode
   */
  public void setTurningBrakeMode(boolean enable);

  /** Updates sensor data from hardware. */
  public void updateData();

  public void setDriveParams(ControlConfig config);

  public void setTurnParams(ControlConfig config);
}
