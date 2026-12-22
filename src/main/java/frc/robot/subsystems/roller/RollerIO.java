package frc.robot.subsystems.roller;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.*;
import frc.robot.utils.MiscUtils.ControlConfig;

import org.littletonrobotics.junction.AutoLog;

/**
 * IO for roller subsystem
 */
public interface RollerIO {
  @AutoLog
  public static class RollerData {
    public int numMotors = 1;
    public Angle position = Degrees.of(0);
    public AngularVelocity velocity = RadiansPerSecond.of(0.0);
    public AngularAcceleration accel = RadiansPerSecondPerSecond.of(0.0);
    public double[] appliedVolts = new double[numMotors];
    public double[] supplyCurrentAmps = new double[numMotors];
    public double[] statorCurrentAmps = new double[numMotors];
  }

  public void updateData();

  public void setVelocity(AngularVelocity velocity);
  public void setVelocityProfiled(AngularVelocity velocity, AngularAcceleration maxAcceleration);

  public void setParams(ControlConfig params);

  public void setVoltage(double volts);

  public void setMotorIdleMode(NeutralModeValue idleMode);
}
