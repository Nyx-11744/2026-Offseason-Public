package frc.robot.subsystems.swerve.gyro;

import static edu.wpi.first.units.Units.*;

import java.util.Queue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.*;
import frc.robot.config.GyroConfig;
import frc.robot.config.RobotConfig;
import frc.robot.subsystems.swerve.PhoenixOdometryThread;

/** 
 * Implementation of the GyroIO for a real Pigeon 2.0
 */
public class GyroReal implements GyroIO {
  private final Pigeon2 gyro = new Pigeon2(RobotConfig.CAN.PIGEON_ID, new CANBus(RobotConfig.CAN.CANIVORE_BUS_NAME));

  private final Pigeon2Configuration config = new Pigeon2Configuration();
  private final MountPoseConfigs mountConfig = new MountPoseConfigs();

  private final StatusSignal<Angle> yawSignal = gyro.getYaw();
  private final Queue<Double> yawTimestampQueue;
  private final Queue<Double> yawPositionQueue;

  public GyroDataAutoLogged data = new GyroDataAutoLogged();

  public GyroReal(GyroDataAutoLogged moduleData) {
    data = moduleData;

    Rotation3d mountOrientation = GyroConfig.MOUNT_ORIENTATION;

    mountConfig
        .withMountPoseYaw(mountOrientation.getMeasureZ().in(Degrees))
        .withMountPosePitch(mountOrientation.getMeasureY().in(Degrees))
        .withMountPoseRoll(mountOrientation.getMeasureX().in(Degrees));

    config.withGyroTrim(GyroConfig.TRIM_CONFIG);
    config.withMountPose(mountConfig);

    gyro.reset();
    gyro.getConfigurator().apply(config);

    yawSignal.setUpdateFrequency(RobotConfig.General.ODOMETRY_FREQUENCY_HZ);
    gyro.optimizeBusUtilization(RobotConfig.Optimizations.ESSENTIAL_CAN_REFRESH_HZ, 0);

    yawTimestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
    yawPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(yawSignal);
  }

  @Override
  public void updateData() {
    data.yaw = yawSignal.getValue();

    data.odometryYawTimestamps = yawTimestampQueue.stream().mapToDouble(Double::doubleValue).toArray();
    data.odometryYawPositions = yawPositionQueue.stream()
        .map(Rotation2d::fromDegrees)
        .toArray(Rotation2d[]::new);
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }

  @Override
  public void reset(Angle rotation) {
    gyro.setYaw(rotation.plus(Degrees.of(180)));
    // gyro.reset();
  }
}
