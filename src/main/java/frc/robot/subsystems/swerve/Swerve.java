package frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.*;

import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;

import org.littletonrobotics.junction.Logger;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.config.RobotConfig;
import frc.robot.config.RobotConfig.RobotType;
import frc.robot.config.SwerveConfig;
import frc.robot.config.SwerveConfig.Control;
import frc.robot.config.SwerveConfig.Drivetrain;
import frc.robot.config.SwerveConfig.PoseEstimator;
import frc.robot.subsystems.swerve.gyro.GyroDataAutoLogged;
import frc.robot.subsystems.swerve.gyro.GyroIO;
import frc.robot.subsystems.swerve.gyro.GyroSim;
import frc.robot.subsystems.swerve.gyro.GyroReal;
import frc.robot.utils.LoggedTracer;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.TunableInput;

/**
 * Subsystem class for swerve drive, used to manage four swerve modules and set
 * their states. Also includes a pose estimator, gyro, and logging information.
 *
 * Rotation standard: everything is relative to blue alliance. 
 * 0 is from blue alliance wall, counter-clockwise positive.
 */
public class Swerve extends SubsystemBase {

  public static final Lock odometryLock = new ReentrantLock();

  private final SwerveModuleState[] moduleDesiredStates = new SwerveModuleState[4];
  private final SwerveModuleState[] moduleRealStates = new SwerveModuleState[4];
  private final SwerveModuleState[] absoluteEncoderStates = new SwerveModuleState[4];

  private final SwerveModule[] modules = new SwerveModule[4];
  private final SwerveModulePosition[] modulePositionsBuffer = new SwerveModulePosition[4];

  private final GyroIO gyro;
  private final GyroDataAutoLogged gyroData = new GyroDataAutoLogged();

  private ChassisSpeeds desiredChassisSpeeds = new ChassisSpeeds();

  private boolean isHeadingLocked = false;
  private Rotation2d lockedHeading = null;

  private boolean isXstance = false;

  private double teleopMult = 1.0;

  private final SwerveDrivePoseEstimator swerveDrivePoseEstimator;

  private final PIDController autoXController = new PIDController(
      SwerveConfig.Control.TRANSLATE_PID[0],
      SwerveConfig.Control.TRANSLATE_PID[1],
      SwerveConfig.Control.TRANSLATE_PID[2]);
  private final PIDController autoYController = new PIDController(
      SwerveConfig.Control.TRANSLATE_PID[0],
      SwerveConfig.Control.TRANSLATE_PID[1],
      SwerveConfig.Control.TRANSLATE_PID[2]);
  private final PIDController autoTurnController = new PIDController(
      SwerveConfig.Control.ROTATE_PID[0],
      SwerveConfig.Control.ROTATE_PID[1],
      SwerveConfig.Control.ROTATE_PID[2]);

  // tunables for auto & autoaim
  private final TunableInput<Double> translateKP = TunableInput.number(
      "Swerve/Auto/Translate/kP", SwerveConfig.Control.TRANSLATE_PID[0]);
  private final TunableInput<Double> translateKI = TunableInput.number(
      "Swerve/Auto/Translate/kI", SwerveConfig.Control.TRANSLATE_PID[1]);
  private final TunableInput<Double> translateKD = TunableInput.number(
      "Swerve/Auto/Translate/kD", SwerveConfig.Control.TRANSLATE_PID[2]);
  private final TunableInput<Double> rotateKP = TunableInput.number(
      "Swerve/Auto/Rotate/kP", SwerveConfig.Control.ROTATE_PID[0]);
  private final TunableInput<Double> rotateKI = TunableInput.number(
      "Swerve/Auto/Rotate/kI", SwerveConfig.Control.ROTATE_PID[1]);
  private final TunableInput<Double> rotateKD = TunableInput.number(
      "Swerve/Auto/Rotate/kD", SwerveConfig.Control.ROTATE_PID[2]);

  private final TunableInput<Double> translateToleranceInches = TunableInput.number(
      "Swerve/Auto/Tolerances/Translate (in)",
      RobotConfig.Accuracy.Swerve.TRANSLATE_TOLERANCE.in(Inches));
  private final TunableInput<Double> rotationToleranceDegrees = TunableInput.number(
      "Swerve/Auto/Tolerances/Rotate (degs)",
      RobotConfig.Accuracy.Swerve.ROTATION_TOLERANCE.in(Degrees));

  // Track the last requested drive goal so we can reset controllers when the
  // goal changes. Without this, the profiled controllers may continue from
  // their previous internal setpoints and cause the robot to move toward the
  // previous goal before correcting to the new goal.
  private Pose2d lastDriveGoal = null;

  public Swerve() {
    RobotType robotType = MiscUtils.getRobotType();
    Logger.recordOutput("Swerve/RobotType", robotType.name());

    SwerveModuleType moduleType;

    switch (robotType) {
      case SIM:
        moduleType = SwerveModuleType.SIM;
        gyro = new GyroSim(gyroData);
        break;
      case REAL:
      default:
        moduleType = SwerveModuleType.TALON;
        gyro = new GyroReal(gyroData);
        break;
    }

    for (int i = 0; i < modules.length; i++) {
      modules[i] = new SwerveModule(i, moduleType);
    }

    // Initialize pose estimator
    swerveDrivePoseEstimator = new SwerveDrivePoseEstimator(
        Drivetrain.DRIVE_KINEMATICS,
        new Rotation2d(),
        getModulePositions(),
        PoseEstimator.INITIAL_POSE,
        PoseEstimator.STATE_STD_DEVS,
        PoseEstimator.VISION_STD_DEVS);

    // Configure auto PID controllers
    autoXController.reset();
    autoYController.reset();
    autoTurnController.enableContinuousInput(-Math.PI, Math.PI);
    autoTurnController.reset();

    autoXController.setIntegratorRange(-Control.TRANSLATE_I_RANGE, Control.TRANSLATE_I_RANGE);
    autoYController.setIntegratorRange(-Control.TRANSLATE_I_RANGE, Control.TRANSLATE_I_RANGE);
    autoTurnController.setIntegratorRange(-Control.ROTATE_I_RANGE, Control.ROTATE_I_RANGE);

    PhoenixOdometryThread.getInstance().start();
  }

  public SwerveDrivePoseEstimator getSwerveDrivePoseEstimator() {
    return swerveDrivePoseEstimator;
  }

  private SwerveModulePosition[] getModulePositions() {
    for (int i = 0; i < modules.length; i++) {
      modulePositionsBuffer[i] = modules[i].getPosition();
    }
    return modulePositionsBuffer;
  }

  /**
   * @return robot-relative chassis speeds
   */
  public ChassisSpeeds getChassisSpeeds() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }

    return Drivetrain.DRIVE_KINEMATICS.toChassisSpeeds(states);
  }

  /**
   * @return if swerve is in X stance or not
   */
  public boolean getXStance() {
    return this.isXstance;
  }

  /**
   * @return field-relative chassis speeds
   */
  public ChassisSpeeds getFieldRelativeChassisSpeeds() {
    return ChassisSpeeds.fromRobotRelativeSpeeds(getChassisSpeeds(), getPose().getRotation());
  }

  /**
   * @return Current rotation
   */
  public Rotation2d getRotation() {
    return Rotation2d.fromRadians(gyroData.yaw.in(Radians));
  }

  /**
   * @return Current pose on the field
   */
  public Pose2d getPose() {
    return swerveDrivePoseEstimator.getEstimatedPosition();
  }

  /**
   * 
   * @return If rotation matches locked target rotation
   */
  public boolean getIsAimed() {
    if (isHeadingLocked) {
      return MiscUtils.withinMargin(
          Degrees.of(rotationToleranceDegrees.get()).in(Radians),
          lockedHeading.getRadians(),
          getPose().getRotation().getRadians());
    } else
      return false;
  }

  public SwerveDrivePoseEstimator getPoseEstimator() {
    return swerveDrivePoseEstimator;
  }

  public boolean getIsStopped() {
    var chassisSpeeds = getChassisSpeeds();

    return MiscUtils.isStopped(chassisSpeeds.vxMetersPerSecond)
        && MiscUtils.isStopped(chassisSpeeds.vyMetersPerSecond)
        && MiscUtils.isStopped(chassisSpeeds.omegaRadiansPerSecond);
  }

  /**
   * Sets individual module states with desaturation.
   *
   * @param desiredStates Array of desired module states
   */
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, Control.MAX_VELOCITY.in(MetersPerSecond));
    for (int i = 0; i < modules.length; i++) {
      modules[i].setDesiredState(desiredStates[i]);
    }
  }

  /**
   * Sets brake mode for all modules.
   *
   * @param enable True to enable brake mode, false for coast
   */
  public void setBrakeMode(boolean enable) {
    for (SwerveModule module : modules) {
      module.setBrakeMode(enable);
    }
  }

  public void setOdometry(Pose2d pose) {
    // reset(pose.getRotation().getMeasure());
    Rotation2d gyroHeading = Rotation2d.fromRadians(gyroData.yaw.in(Radians));
    swerveDrivePoseEstimator.resetPosition(gyroHeading, getModulePositions(), pose);

    resetAutoControllers(pose);
  }

  public void setXStance(boolean doXStance) {
    this.isXstance = doXStance;
  }

  /**
   * Scales teleop drive commands by this factor (eg 0.8 for 80% speed)
   * Applies to BOTH translation and rotation alike
   * Used in teleopcommand
   */
  public void setTeleopMult(double multiplier) {
    this.teleopMult = multiplier;
  }

  public double getTeleopMult() {
    return teleopMult;
  }

  public void driveFieldRelative(ChassisSpeeds chassisSpeeds) {
    if (isHeadingLocked && lockedHeading != null) {
      double omega = autoTurnController.calculate(getPose().getRotation().getRadians(), lockedHeading.getRadians());

      // within tolerance
      if (getIsAimed()) {
        omega = 0;
      }

      chassisSpeeds = new ChassisSpeeds(
          chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond, omega);
    }
    desiredChassisSpeeds = chassisSpeeds;
  }

  public void lockHeading(Rotation2d heading) {
    this.lockedHeading = heading;
    this.isHeadingLocked = true;
  }

  public void unlockHeading() {
    this.isHeadingLocked = false;
    this.lockedHeading = null;
  }

  public void driveToSample(SwerveSample sample) {
    Pose2d pose = getPose();

    double xCorrection = autoXController.calculate(pose.getX(), sample.x);
    double yCorrection = autoYController.calculate(pose.getY(), sample.y);

    double targetAngle = sample.heading;

    double omegaCorrection = autoTurnController.calculate(pose.getRotation().getRadians(), targetAngle);

    // within tolerance
    boolean atGoal = pose.getTranslation().getDistance(new Translation2d(sample.x, sample.y)) <= Inches
        .of(translateToleranceInches.get()).in(Meters)
        && MiscUtils.withinMargin(
            Degrees.of(rotationToleranceDegrees.get()).in(Radians),
            pose.getRotation().getRadians(),
            targetAngle);

    if (atGoal) {
      xCorrection = 0;
      yCorrection = 0;
      omegaCorrection = 0;
    }

    double vx = sample.vx + xCorrection;
    double vy = sample.vy + yCorrection;
    double omega = sample.omega + omegaCorrection;

    ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, pose.getRotation());

    Logger.recordOutput("Auto/DesiredSample", sample);
    Logger.recordOutput("Auto/DesiredPose", sample.getPose());
    Logger.recordOutput("Auto/DesiredChassisSpeed", sample.getChassisSpeeds());

    driveFieldRelative(speeds);
  }

  public void driveToSample(SwerveSample sample, boolean isFlipped) {

    double y = isFlipped ? MiscUtils.fieldFlipY(sample.y) : sample.y;
    double vy = isFlipped ? -sample.vy : sample.vy;
    double ay = isFlipped ? -sample.ay : sample.ay;

    Rotation2d heading = isFlipped ? new Rotation2d(sample.heading) : new Rotation2d(-sample.heading);
    Rotation2d omega = isFlipped ? new Rotation2d(sample.omega) : new Rotation2d(-sample.omega);

    SwerveSample newSample = new SwerveSample(
        sample.t,
        sample.x,
        y,
        heading.getRadians(),
        sample.vx,
        vy,
        omega.getRadians(),
        sample.ax,
        ay,
        sample.alpha,
        new double[4],
        new double[4]);

    driveToSample(newSample);
  }

  public void driveToPose(Pose2d pose) {
    SwerveSample sample = new SwerveSample(
        0,
        pose.getX(),
        pose.getY(),
        pose.getRotation().getRadians(),
        0,
        0,
        0,
        0,
        0,
        0,
        new double[4],
        new double[4]);

    driveToSample(sample);
  }

  public void lockModules() {
    Rotation2d[] lockAngles = {
        Rotation2d.fromDegrees(45),
        Rotation2d.fromDegrees(135),
        Rotation2d.fromDegrees(135),
        Rotation2d.fromDegrees(225)
    };
    for (int i = 0; i < modules.length; i++) {
      modules[i].setDesiredState(new SwerveModuleState(0, lockAngles[i]));
    }
  }

  public void stopModules() {
    for (SwerveModule module : modules) {
      module.stop();
    }
    // Clear last drive goal so controllers won't try to continue a previous profile.
    lastDriveGoal = null;
  }

  public void updateOdometry() {

    odometryLock.lock();
    try {
      for (SwerveModule module : modules) {
        module.updateInputs();
      }
      gyro.updateData();
    } finally {
      odometryLock.unlock();
    }

    double[] sampleTimestamps = gyroData.odometryYawTimestamps;
    int sampleCount = sampleTimestamps.length;

    for (int i = 0; i < sampleCount; i++) {
      for (int m = 0; m < modules.length; m++) {
        modulePositionsBuffer[m] = modules[m].getOdometryPositions()[i];
      }

      swerveDrivePoseEstimator.updateWithTime(
          sampleTimestamps[i], gyroData.odometryYawPositions[i], modulePositionsBuffer);
    }

    if (sampleCount == 0) {
      swerveDrivePoseEstimator.update(getRotation(), getModulePositions());
    }
  }

  public void addVisionMeasurement(Pose2d pose, double timestamp) {
    if (RobotConfig.Optimizations.USE_VISION) {
      swerveDrivePoseEstimator.addVisionMeasurement(pose, timestamp);
    }
  }

  public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
    if (RobotConfig.Optimizations.USE_VISION) {
      swerveDrivePoseEstimator.addVisionMeasurement(pose, timestamp, stdDevs);
    }
  }

  public void reset() {
    Rotation2d targetRotation = MiscUtils.isBlueAlliance() ? Rotation2d.fromDegrees(0) : Rotation2d.fromDegrees(180);
    gyro.reset(targetRotation.getMeasure());

    swerveDrivePoseEstimator.resetPosition(
        targetRotation,
        getModulePositions(),
        new Pose2d(swerveDrivePoseEstimator.getEstimatedPosition().getTranslation(), targetRotation));

    resetAutoControllers(swerveDrivePoseEstimator.getEstimatedPosition());

    System.out.println("Reset Gyro");
  }

  public void reset(Angle gyroAngle) {
    gyro.reset(gyroAngle);

    Rotation2d targetRotation = Rotation2d.fromRadians(gyroAngle.in(Radians));

    swerveDrivePoseEstimator.resetPosition(
        targetRotation,
        getModulePositions(),
        new Pose2d(swerveDrivePoseEstimator.getEstimatedPosition().getTranslation(), targetRotation));

    resetAutoControllers(swerveDrivePoseEstimator.getEstimatedPosition());

    System.out.println("Reset Gyro");
  }

  private void resetAutoControllers(Pose2d pose) {
    autoXController.reset();
    autoYController.reset();
    autoTurnController.reset();
  }

  /** Logs all swerve output telemetry data (non-input data). */
  private void logData() {
    Logger.processInputs("Swerve/GyroData", gyroData);

    for (int i = 0; i < modules.length; i++) {
      moduleDesiredStates[i] = modules[i].getDesiredState();
      moduleRealStates[i] = modules[i].getState();

      absoluteEncoderStates[i] = new SwerveModuleState(
          0, new Rotation2d(modules[i].getModuleData().absoluteEncoderPosition));
    }

    Logger.recordOutput("Swerve/RealStates", moduleRealStates);
    Logger.recordOutput("Swerve/DesiredStates", moduleDesiredStates);
    Logger.recordOutput("Swerve/AbsoluteEncoderStates", absoluteEncoderStates);

    Logger.recordOutput("Swerve/Pose", getPose());
    Logger.recordOutput("Swerve/ActualPosition/x", getPose().getX());
    Logger.recordOutput("Swerve/ActualPosition/y", getPose().getY());

    Logger.recordOutput("Swerve/RealChassisSpeeds", getChassisSpeeds());
    Logger.recordOutput("Swerve/DesiredChassisSpeeds", desiredChassisSpeeds);

    String currentCommand = this.getCurrentCommand() == null ? "None" : this.getCurrentCommand().getName();
    Logger.recordOutput("Swerve/CurrentCommand", currentCommand);

  }

  /**
   * Update the auto controllers with the correct PID vals
   */
  private void refreshTunables() {
    autoXController.setPID(translateKP.get(), translateKI.get(), translateKD.get());
    autoYController.setPID(translateKP.get(), translateKI.get(), translateKD.get());
    autoTurnController.setPID(rotateKP.get(), rotateKI.get(), rotateKD.get());
  }

  @Override
  public void periodic() {
    refreshTunables();

    for (SwerveModule module : modules) {
      module.periodic();
    }

    updateOdometry();
    logData();

    if (this.isXstance) {
      lockModules();
    } else {
      SwerveModuleState[] desiredStates = Drivetrain.DRIVE_KINEMATICS.toSwerveModuleStates(desiredChassisSpeeds);
      setModuleStates(desiredStates);
    }

    LoggedTracer.record("Swerve");
  }
}
