package frc.robot.subsystems.swerve.gyro;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;

/** 
 * IO interface for Pigeon 2.0 gyros
 */
public interface GyroIO {
  @AutoLog
  public class GyroData {
    public Angle yaw = Radians.of(0);
    public double lastUpdateS = 0.0;

    public double[] odometryYawTimestamps = new double[] {};
    public Rotation2d[] odometryYawPositions = new Rotation2d[] {};
  }

  public void updateData();

  public void reset(Angle rotation);
}
