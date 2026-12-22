package frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.*;
import edu.wpi.first.units.measure.LinearVelocity;
import frc.robot.config.RobotConfig;
import frc.robot.config.SwerveConfig.Control;
import frc.robot.config.SwerveConfig.Drivetrain;
import frc.robot.subsystems.swerve.real.SwerveModuleReal;
import frc.robot.subsystems.swerve.sim.SwerveModuleSim;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.TunableInput;
import org.littletonrobotics.junction.Logger;

/**
 * General class for swerve modules that interacts with the interface. 
 * Handles all logic relating to individual swerve modules
 */
public class SwerveModule {
  private final String name;
  private SwerveModuleState desiredState = new SwerveModuleState();

  private static MiscUtils.ControlConfig driveConfig = Control.MODULE_DRIVE_CONFIG.get();
  private static MiscUtils.ControlConfig turnConfig = Control.MODULE_TURN_CONFIG.get();

  private final SwerveModuleIO moduleIO;
  private final SwerveModuleDataAutoLogged moduleData = new SwerveModuleDataAutoLogged();

  private static TunableInput<Double> tunableDriveKS = TunableInput.number("Swerve/Modules/Drive/kS", driveConfig.kS);
  private static TunableInput<Double> tunableDriveKV = TunableInput.number("Swerve/Modules/Drive/kV", driveConfig.kV);
  private static TunableInput<Double> tunableDriveKA = TunableInput.number("Swerve/Modules/Drive/kA", driveConfig.kA);

  private static TunableInput<Double> tunableDriveKP = TunableInput.number("Swerve/Modules/Drive/kP", driveConfig.kP);
  private static TunableInput<Double> tunableDriveKI = TunableInput.number("Swerve/Modules/Drive/kI", driveConfig.kI);
  private static TunableInput<Double> tunableDriveKD = TunableInput.number("Swerve/Modules/Drive/kD", driveConfig.kD);

  private static TunableInput<Boolean> useDriveTunableVoltage = TunableInput.bool("Swerve/Modules/Drive/Use Tunable Voltage", false);
  private static TunableInput<Double> tunableDriveVoltage = TunableInput.number("Swerve/Modules/Drive/Tunable Voltage", 0.0);

  private static TunableInput<Double> tunableTurnKS = TunableInput.number("Swerve/Modules/Turn/kS", turnConfig.kS);
  private static TunableInput<Double> tunableTurnKV = TunableInput.number("Swerve/Modules/Turn/kV", turnConfig.kV);
  private static TunableInput<Double> tunableTurnKA = TunableInput.number("Swerve/Modules/Turn/kA", turnConfig.kA);

  private static TunableInput<Double> tunableTurnKP = TunableInput.number("Swerve/Modules/Turn/kP", turnConfig.kP);
  private static TunableInput<Double> tunableTurnKI = TunableInput.number("Swerve/Modules/Turn/kI", turnConfig.kI);
  private static TunableInput<Double> tunableTurnKD = TunableInput.number("Swerve/Modules/Turn/kD", turnConfig.kD);

private static TunableInput<Boolean> useTunableTurnVolts = TunableInput.bool("Swerve/Modules/Turn/Use Tunable Voltage", false);
  private static TunableInput<Double> tunableTurnVolts = TunableInput.number("Swerve/Modules/Turn/Tunable Voltage", 0.0);

  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  TunableInput<Double> tunableOffset;

  /**
   * Constructs a new SwerveModule.
   *
   * @param index        The module index (0-3)
   * @param SwerveModule The hardware IO implementation
   */
  public SwerveModule(int index, SwerveModuleType type) {
    name = Drivetrain.MODULE_NAMES.get(index);

    switch (type) {
      case SIM:
        moduleIO = new SwerveModuleSim(index, moduleData);
        break;
      case TALON:
      default:
        moduleIO = new SwerveModuleReal(index, moduleData);
        break;
    }

    Logger.recordOutput("Swerve/Module " + name + "/Type", type.name());

    moduleIO.setDriveParams(driveConfig);
    moduleIO.setTurnParams(turnConfig);
  }

  /**
   * @return The module name (e.g. "Front Left")
   */
  public String getName() {
    return name;
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(
        moduleData.driveVelocity, new Rotation2d(moduleData.turnPosition));
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        moduleData.drivePosition, new Rotation2d(moduleData.turnPosition));
  }

  public SwerveModuleState getDesiredState() {
    return desiredState;
  }

  public SwerveModuleDataAutoLogged getModuleData() {
    return moduleData;
  }

  public void setDesiredState(SwerveModuleState state) {
    desiredState = state;
    desiredState.optimize(new Rotation2d(moduleData.turnPosition));
  }

  /**
   * Sets the drive motor speed.
   *
   * @param target The target velocity in m/s
   */
  public void runDriveSpeed(LinearVelocity target) {
    if (MiscUtils.isStopped(target)) {
      moduleIO.setDriveVoltage(0.0);
      return;
    }
    moduleIO.setDriveVelocity(target);

    Logger.recordOutput("Swerve/Module " + name + "/Drive Target MPS", target.in(MetersPerSecond));
  }

  /**
   * Sets the turn motor position.
   *
   * @param position The target angle setpoint
   */
  public void runTurnPosition(Rotation2d position) {
    boolean withinMargin = MiscUtils.withinMargin(
        RobotConfig.Accuracy.Swerve.MODULE_ROTATION_TOLERANCE.in(Radians),
        position.getRadians(),
        moduleData.turnPosition.in(Radians));

    moduleIO.setTurnPosition(position.getMeasure(), withinMargin);

    Logger.recordOutput("Swerve/Module " + name + "/Turn Target Rad", position.getRadians());
    Logger.recordOutput("Swerve/Module " + name + "/Turn Within Margin", withinMargin);
  }

  /**
   * Sets the drive motor voltage directly.
   *
   * @param volts The voltage to apply
   */
  public void setDriveVoltage(double volts) {
    moduleIO.setDriveVoltage(volts);
  }

  /**
   * Sets the turn motor voltage directly.
   *
   * @param volts The voltage to apply
   */
  public void setTurnVoltage(double volts) {
    moduleIO.setTurnVoltage(volts);
  }

  /**
   * Enables or disables brake mode on both motors.
   *
   * @param enabled True to enable brake mode, false for coast
   */
  public void setBrakeMode(boolean enabled) {
    moduleIO.setDriveBrakeMode(enabled);
    moduleIO.setTurningBrakeMode(enabled);
  }

  /**
   * @return One SwerveModulePosition per high-frequency odometry sample collected
   *         since the
   *         last updateInputs() call - sample count/timing comes from the gyro's
   *         odometryYawTimestamps, since every signal is sampled together on the
   *         same tick.
   */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Stops both drive and turn motors. */
  public void stop() {
    setDriveVoltage(0);
    setTurnVoltage(0);
  }

  /** Update inputs. */
  public void updateInputs() {
    moduleIO.updateData();
    Logger.processInputs("Swerve/Module " + name, moduleData);

    // Calculate positions for high-frequency odometry.
    int sampleCount = moduleData.odometryDrivePositionsMeters.length;
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      double positionMeters = moduleData.odometryDrivePositionsMeters[i];
      Rotation2d angle = moduleData.odometryTurnPositions[i];
      odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
    }
  }

  /** Refreshes the tunable parameters for the drive and turn controllers. */
  public void refreshTunables() {
    driveConfig.kP(tunableDriveKP.get())
        .kI(tunableDriveKI.get())
        .kD(tunableDriveKD.get())
        .kS(tunableDriveKS.get())
        .kV(tunableDriveKV.get())
        .kA(tunableDriveKA.get());
    moduleIO.setDriveParams(driveConfig);

    turnConfig.kP(tunableTurnKP.get())
        .kI(tunableTurnKI.get())
        .kD(tunableTurnKD.get())
        .kS(tunableTurnKS.get())
        .kV(tunableTurnKV.get())
        .kA(tunableTurnKA.get());
    moduleIO.setTurnParams(turnConfig);
  }

  /**
   * Updates module data from hardware. Called periodically by the swerve
   * subsystem.
   */
  public void periodic() {
    refreshTunables();

    if (useDriveTunableVoltage.get()){
      setDriveVoltage(tunableDriveVoltage.get());
    } else {
      runDriveSpeed(MetersPerSecond.of(desiredState.speedMetersPerSecond));
    }

    if (useTunableTurnVolts.get()){
      setTurnVoltage(tunableTurnVolts.get());
    } else {
      runTurnPosition(desiredState.angle);
    }
  }
}
