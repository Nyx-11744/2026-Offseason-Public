package frc.robot.subsystems.swerve.gyro;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Robot;
import frc.robot.config.RobotConfig;

/**
 * Simulation implementation for a gyroscope.
 */
public class GyroSim implements GyroIO {
  private Rotation2d yaw = new Rotation2d(0);

  private final GyroDataAutoLogged data;

  public GyroSim(GyroDataAutoLogged moduleData) {
    data = moduleData;
  }

  @Override
  public void updateData() {
    double deltaT = RobotConfig.General.SUBSYSTEM_LOOP_TIME_S;

    double angleDiffRad = Robot.swerve.getChassisSpeeds().omegaRadiansPerSecond * deltaT;
    yaw = yaw.plus(Rotation2d.fromRadians(angleDiffRad));

    data.yaw = yaw.getMeasure();
    data.lastUpdateS = Timer.getTimestamp();

    data.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
    data.odometryYawPositions = new Rotation2d[] {yaw};
  }

  @Override
  public void reset(Angle yaw) {
    this.yaw = new Rotation2d(yaw.in(Radians));
    data.yaw = this.yaw.getMeasure();
  }
}
