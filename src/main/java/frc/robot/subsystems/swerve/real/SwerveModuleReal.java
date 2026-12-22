package frc.robot.subsystems.swerve.real;

import static edu.wpi.first.units.Units.*;

import java.util.Queue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.*;
import frc.robot.config.RobotConfig;
import frc.robot.config.SwerveConfig;
import frc.robot.config.RobotConfig.CAN;
import frc.robot.config.SwerveConfig.Control;
import frc.robot.config.SwerveConfig.Drivetrain;
import frc.robot.config.SwerveConfig.Motor;
import frc.robot.subsystems.swerve.PhoenixOdometryThread;
import frc.robot.subsystems.swerve.SwerveModuleDataAutoLogged;
import frc.robot.subsystems.swerve.SwerveModuleIO;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TalonWrapper;

/**
 * Implementation of the IO for a real TalonFX swerve module
 */
public class SwerveModuleReal implements SwerveModuleIO {

	private final SwerveModuleDataAutoLogged data;
	private final TalonWrapper drive;
	private final TalonWrapper turn;
	private final CANcoder absoluteEncoder;
	private final double wheelCircumferenceMeters;

	private final StatusSignal<Angle> drivePositionSignal;
	private final StatusSignal<Angle> turnPositionSignal;

	private final Queue<Double> timestampQueue;
	private final Queue<Double> drivePositionQueue;
	private final Queue<Double> turnPositionQueue;

	public SwerveModuleReal(int index, SwerveModuleDataAutoLogged moduleData) {
		data = moduleData;
		data.index = index;

		drive = TalonWrapper.of(CAN.DRIVE_MOTOR_IDS[index], RobotConfig.CAN.CANIVORE_BUS_NAME);
		turn = TalonWrapper.of(CAN.TURN_MOTOR_IDS[index], RobotConfig.CAN.CANIVORE_BUS_NAME);

		wheelCircumferenceMeters = Math.PI * Drivetrain.WHEEL_DIAMETER.in(Meters);

		drive
				.setGearRatio(Motor.DRIVE_GEARING)
				.setSupplyCurrentLimit(SwerveConfig.Motor.DRIVE_SUPPLY_CURRENT_LIMIT.in(Amps))
				.setStatorCurrentLimit(SwerveConfig.Motor.DRIVE_STATOR_CURRENT_LIMIT.in(Amps))
				.setInverted(Motor.DRIVE_INVERTED[index])
				.setBrakeMode(NeutralModeValue.Brake)
				.setEnableFOC(true)
				.setParams(Control.MODULE_DRIVE_CONFIG.get());

		absoluteEncoder = new CANcoder(CAN.CANCODER_IDS[index], new CANBus(RobotConfig.CAN.CANIVORE_BUS_NAME));

		absoluteEncoder.optimizeBusUtilization();
		absoluteEncoder
				.getAbsolutePosition()
				.setUpdateFrequency(RobotConfig.Optimizations.ESSENTIAL_CAN_REFRESH_HZ);
		absoluteEncoder
				.getVelocity()
				.setUpdateFrequency(RobotConfig.Optimizations.ESSENTIAL_CAN_REFRESH_HZ);

		turn
				.setFusedCANcoder(CAN.CANCODER_IDS[index], Motor.TURN_GEARING)
				.setSupplyCurrentLimit(SwerveConfig.Motor.TURN_SUPPLY_CURRENT_LIMIT.in(Amps))
				.setStatorCurrentLimit(SwerveConfig.Motor.TURN_STATOR_CURRENT_LIMIT.in(Amps))
				.setInverted(Motor.TURN_INVERTED[index])
				.setPositionWrapping(-0.5, 0.5) // 0.5 mechanism rotations either direction
				.setContinuousWrap(true)
				.setBrakeMode(NeutralModeValue.Brake)
				.setParams(Control.MODULE_TURN_CONFIG.get());

		drivePositionSignal = drive.getTalon().getPosition();
		turnPositionSignal = turn.getTalon().getPosition();
		drivePositionSignal.setUpdateFrequency(RobotConfig.General.ODOMETRY_FREQUENCY_HZ);
		turnPositionSignal.setUpdateFrequency(RobotConfig.General.ODOMETRY_FREQUENCY_HZ);

		timestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
		drivePositionQueue = PhoenixOdometryThread.getInstance().registerSignal(drivePositionSignal.clone());
		turnPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(turnPositionSignal.clone());
	}

	@Override
	public void setDriveVoltage(double volts) {
		double clamped = MiscUtils.voltageClamp(volts);
		data.driveDesiredVolts = clamped;
		drive.setVoltage(clamped);
	}

	@Override
	public void setTurnVoltage(double volts) {
		double clamped = MiscUtils.voltageClamp(volts);
		data.turnDesiredVolts = clamped;
		turn.setVoltage(clamped);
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
	public void setDriveBrakeMode(boolean enable) {
		drive.setBrakeMode(enable ? NeutralModeValue.Brake : NeutralModeValue.Coast);
	}

	@Override
	public void setTurningBrakeMode(boolean enable) {
		turn.setBrakeMode(enable ? NeutralModeValue.Brake : NeutralModeValue.Coast);
	}

	@Override
	public void updateData() {
		// Drive: getPosition() returns wheel rotations,
		// converts rotations -> meters by multiplying by wheel circumference
		data.drivePosition = Meters.of(drive.getPosition().in(Rotations) * wheelCircumferenceMeters);
		data.driveVelocity = MetersPerSecond.of(drive.getVelocity().in(RotationsPerSecond) * wheelCircumferenceMeters);
		data.driveAppliedVolts = drive.getAppliedVolts().in(Volts);
		data.driveCurrentAmps = drive.getCurrent().in(Amps);
		data.driveTempCelcius = drive.getTemperature().in(Celsius);

		data.absoluteEncoderPosition = absoluteEncoder.getAbsolutePosition().getValue();

		data.turnPosition = turn.getPosition();
		data.turnVelocityRadPerSec = turn.getVelocity();
		data.turnAppliedVolts = turn.getAppliedVolts().in(Volts);
		data.turnCurrentAmps = turn.getCurrent().in(Amps);
		data.turnTempCelcius = turn.getTemperature().in(Celsius);

		data.odometryDrivePositionsMeters = drivePositionQueue.stream()
				.mapToDouble(rotations -> rotations * wheelCircumferenceMeters).toArray();
		data.odometryTurnPositions = turnPositionQueue.stream()
				.map(Rotation2d::fromRotations)
				.toArray(Rotation2d[]::new);
		timestampQueue.clear();
		drivePositionQueue.clear();
		turnPositionQueue.clear();
	}

	@Override
	public void setDriveParams(ControlConfig config) {
		drive.setParams(config);
	}

	@Override
	public void setTurnParams(ControlConfig config) {
		turn.setParams(config);
	}
}