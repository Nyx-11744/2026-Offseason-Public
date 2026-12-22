package frc.robot.subsystems.swerve.sim;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.config.RobotConfig;
import frc.robot.config.RobotConfig.CAN;
import frc.robot.config.SwerveConfig.Control;
import frc.robot.config.SwerveConfig.Drivetrain;
import frc.robot.config.SwerveConfig.Motor;
import frc.robot.subsystems.swerve.SwerveModuleDataAutoLogged;
import frc.robot.subsystems.swerve.SwerveModuleIO;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TalonWrapper;

/**
 * Simulation implementation for swerve modules. Inspired by 6328's Swerve Sim.
 */
public class SwerveModuleSim implements SwerveModuleIO {

  private final SwerveModuleDataAutoLogged data;
  private final TalonWrapper drive;
  private final TalonWrapper turn;
  private final double wheelCircumferenceMeters;

  private final LinearSystem<N1, N1, N1> drivePlant = LinearSystemId.createFlywheelSystem(
      DCMotor.getKrakenX60(1), Drivetrain.TRANSLATE_MOI, Motor.DRIVE_GEARING);
  private final FlywheelSim driveSim = new FlywheelSim(drivePlant, DCMotor.getKrakenX60(1), 0.0);

  private final LinearSystem<N1, N1, N1> turnPlant = LinearSystemId.createFlywheelSystem(
      DCMotor.getKrakenX60(1), Drivetrain.ROTATE_MOI, Motor.TURN_GEARING);
  private final FlywheelSim turnSim = new FlywheelSim(turnPlant, DCMotor.getKrakenX60(1), 0.0);

  private Angle driveMechanismPosition = Radians.of(0);
  private Angle turnMechanismPosition = Radians.of(0);
  private LinearVelocity prevDriveVelocity = MetersPerSecond.of(0.0);

  public SwerveModuleSim(int index, SwerveModuleDataAutoLogged moduleData) {
    data = moduleData;
    data.index = index;

    wheelCircumferenceMeters = Math.PI * Drivetrain.WHEEL_DIAMETER.in(Meters);

    drive = TalonWrapper.of(CAN.DRIVE_MOTOR_IDS[index]);
    drive
        .setGearRatio(Motor.DRIVE_GEARING)
        .setInverted(Motor.DRIVE_INVERTED[index])
        .setBrakeMode(NeutralModeValue.Brake)
        .setParams(Control.MODULE_DRIVE_CONFIG.get());

    turn = TalonWrapper.of(CAN.TURN_MOTOR_IDS[index]);
    turn
        .setGearRatio(Motor.TURN_GEARING)
        .setInverted(Motor.TURN_INVERTED[index])
        .setPositionWrapping(-0.5, 0.5) // 0.5 mechanism rotations either direction
        .setContinuousWrap(true)
        .setBrakeMode(NeutralModeValue.Brake)
        .setParams(Control.MODULE_TURN_CONFIG.get());
  }

  @Override
  public void setDriveVoltage(double volts) {
    double apply = MiscUtils.voltageClamp(volts);
    data.driveDesiredVolts = apply;
    drive.setVoltage(apply);
  }

  @Override
  public void setTurnVoltage(double volts) {
    double apply = MiscUtils.voltageClamp(volts);
    data.turnDesiredVolts = apply;
    turn.setVoltage(apply);
  }

  @Override
  public void setDriveVelocity(LinearVelocity velocity) {
    double rotationsPerSec = velocity.in(MetersPerSecond) / wheelCircumferenceMeters;
    drive.setVelocityPID(RotationsPerSecond.of(rotationsPerSec));
  }

  @Override
  public void setTurnPosition(Angle position, boolean withinMargin) {
    if (withinMargin) {
      turn.setVoltage(0.0);
    } else {
      turn.setPositionPID(position);
    }
  }

  @Override
  public void setDriveParams(ControlConfig config) {
    drive.setParams(config);
  }

  @Override
  public void setTurnParams(ControlConfig config) {
    turn.setParams(config);
  }

  @Override
  public void setDriveBrakeMode(boolean enable) {
    drive.setBrakeMode(enable ? NeutralModeValue.Brake : NeutralModeValue.Coast);
  }

  @Override
  public void setTurningBrakeMode(boolean enable) {
    turn.setBrakeMode(enable ? NeutralModeValue.Brake : NeutralModeValue.Coast);
  }

  @Override
  public void updateData() {
    double dt = RobotConfig.General.SUBSYSTEM_LOOP_TIME_S;

    drive.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
    double driveVolts = drive.getSimState().getMotorVoltage();
    driveSim.setInputVoltage(driveVolts);
    driveSim.update(dt);

    turn.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
    double turnVolts = turn.getSimState().getMotorVoltage();
    turnSim.setInputVoltage(turnVolts);
    turnSim.update(dt);

    driveMechanismPosition = driveMechanismPosition.plus(driveSim.getAngularVelocity().times(Seconds.of(dt)));
    turnMechanismPosition = turnMechanismPosition.plus(turnSim.getAngularVelocity().times(Seconds.of(dt)));

    drive.getSimState().setRawRotorPosition(driveMechanismPosition.times(Motor.DRIVE_GEARING));
    drive.getSimState().setRotorVelocity(driveSim.getAngularVelocity().times(Motor.DRIVE_GEARING));

    turn.getSimState().setRawRotorPosition(turnMechanismPosition.times(Motor.TURN_GEARING));
    turn.getSimState().setRotorVelocity(turnSim.getAngularVelocity().times(Motor.TURN_GEARING));

    LinearVelocity driveVelocity =
        MetersPerSecond.of(drive.getVelocity().in(RotationsPerSecond) * wheelCircumferenceMeters);
    LinearAcceleration driveAccel = driveVelocity.minus(prevDriveVelocity).div(Seconds.of(dt));
    prevDriveVelocity = driveVelocity;

    data.drivePosition = Meters.of(drive.getPosition().in(Rotations) * wheelCircumferenceMeters);
    data.driveVelocity = driveVelocity;
    data.driveAcceleration = driveAccel;
    data.driveAppliedVolts = drive.getAppliedVolts().in(Volts);
    data.driveCurrentAmps = Math.abs(driveSim.getCurrentDrawAmps());
    data.driveTempCelcius = 0.0;

    data.turnPosition = turn.getPosition();
    data.absoluteEncoderPosition = turn.getPosition();
    data.turnVelocityRadPerSec = turn.getVelocity();
    data.turnAppliedVolts = turn.getAppliedVolts().in(Volts);
    data.turnCurrentAmps = Math.abs(turnSim.getCurrentDrawAmps());
    data.turnTempCelcius = 0.0;

    data.odometryDrivePositionsMeters = new double[] { data.drivePosition.in(Meters) };
    data.odometryTurnPositions = new Rotation2d[] { new Rotation2d(data.turnPosition) };
  }
}
