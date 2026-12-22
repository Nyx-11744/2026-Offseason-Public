package frc.robot.subsystems.roller;

import static edu.wpi.first.units.Units.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.config.RobotConfig.RobotType;
import frc.robot.config.RollerConfigs.RollerImplementations;
import frc.robot.config.RollerConfigs.RollerStates;
import frc.robot.subsystems.roller.RollerIO.RollerData;
import frc.robot.subsystems.roller.real.RollerReal;
import frc.robot.subsystems.roller.sim.RollerSim;
import frc.robot.utils.LoggedTracer;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TunableInput;

/**
 * Subsystem "framework" to control any and all rollers on the robot
 */
public class Roller extends SubsystemBase {

	private final RollerIO io;
	private final RollerDataAutoLogged data = new RollerDataAutoLogged();
	private final ControlConfig controlConfig;

	private final RollerImplementations implementation;

	private RollerStates state = RollerStates.STOP;

	private AngularVelocity targetVelocity = RadiansPerSecond.of(0);

	private final TunableInput<Double> kP;
	private final TunableInput<Double> kI;
	private final TunableInput<Double> kD;
	private final TunableInput<Double> kS;
	private final TunableInput<Double> kV;
	private final TunableInput<Double> kA;
	private final TunableInput<Boolean> useTunableVoltage;
	private final TunableInput<Double> tunableVoltage;
	private final TunableInput<Boolean> useTunableVelocity;
	private final TunableInput<Double> tunableVelocity;
	private final TunableInput<Boolean> useTunableMaxAccel;
	private final TunableInput<Double> tunableMaxAccel;

	public Roller(RollerImplementations implementation) {
		this.implementation = implementation;

		if (MiscUtils.getRobotType() == RobotType.REAL) {
			io = new RollerReal(implementation, data);
		} else {
			io = new RollerSim(implementation, data);
		}

		io.setMotorIdleMode(implementation.config.idleMode);

		this.controlConfig = implementation.config.CONTROL_CONFIG.get();

		String prefix = "Roller/" + implementation.toString() + "/";
		kP = TunableInput.number(prefix + "kP", controlConfig.kP);
		kI = TunableInput.number(prefix + "kI", controlConfig.kI);
		kD = TunableInput.number(prefix + "kD", controlConfig.kD);
		kS = TunableInput.number(prefix + "kS", controlConfig.kS);
		kV = TunableInput.number(prefix + "kV", controlConfig.kV);
		kA = TunableInput.number(prefix + "kA", controlConfig.kA);
		useTunableVoltage = TunableInput.bool(prefix + "Use Tunable Voltage", false);
		tunableVoltage = TunableInput.number(prefix + "Tunable Voltage", 0);
		useTunableVelocity = TunableInput.bool(prefix + "Use Tunable Velocity", false);
		tunableVelocity = TunableInput.number(prefix + "Tunable Velocity", 0);
		if (implementation.config.profiled) {
			useTunableMaxAccel = TunableInput.bool(prefix + "Use Tunable Max Acceleration", false);
			tunableMaxAccel = TunableInput.number(prefix + "Max Acceleration",
					implementation.config.maxAccel.in(RadiansPerSecondPerSecond));
		} else {
			useTunableMaxAccel = null;
			tunableMaxAccel = null;
		}

		io.setParams(controlConfig);
	}

	// Getters ///////////////////////////////////////////////////////////

	/**
	 * Gets the current state of the roller
	 *
	 * @return Current roller state
	 */
	public RollerStates getState() {
		return state;
	}

	/**
	 * Get the current data of the roller
	 *
	 * @return A RollerData object
	 */
	public RollerData getData() {
		return data;
	}

	/**
	 * Gets the current velocity of the roller
	 *
	 * @return Current roller velocity
	 */
	public AngularVelocity getVelocity() {
		return data.velocity;
	}

	// Setters ///////////////////////////////////////////////////////////

	/**
	 * Sets the current state of the roller
	 *
	 * @param rollerState Target RollerStates object
	 */
	public void setState(RollerStates rollerState) {
		if (useTunableVoltage.get() || useTunableVelocity.get())
			return;

		if (rollerState == null) {
			Logger.recordOutput(
					"Errors/Rollers/" + implementation.toString(), "Attempted to set roller state to null");
			return;
		}

		this.state = rollerState;
	}

	public void setTargetVelocity(AngularVelocity velocity) {
		if (velocity == null) {
			Logger.recordOutput(
					"Errors/Rollers/" + implementation.toString(), "Attempted to set target velocity to null");
			return;
		}

		this.targetVelocity = velocity;
		this.state = RollerStates.VELOCITY_TARGET;
	}

	public AngularVelocity getTargetVelocity() {
		if (useTunableVelocity.get()) {
			return RadiansPerSecond.of(tunableVelocity.get());
		}

		if (state == RollerStates.VELOCITY_TARGET) {
			return targetVelocity;
		}

		return state.rollerVelocity;
	}

	private AngularAcceleration getMaxAcceleration() {
		if (useTunableMaxAccel.get()) {
			return RadiansPerSecondPerSecond.of(tunableMaxAccel.get());
		} else {
			return implementation.config.maxAccel;
		}
	}

	// Misc //////////////////////////////////////////////////////////////

	public boolean isStopped() {
		return MiscUtils.isStopped(
				getVelocity().in(RadiansPerSecond),
				implementation.config.velocityTolerance.in(RadiansPerSecond));
	}

	public boolean isStableState() {
		boolean withinTolerance = MiscUtils.withinMargin(
				implementation.config.velocityTolerance.in(RadiansPerSecond),
				getTargetVelocity().in(RadiansPerSecond),
				getVelocity().in(RadiansPerSecond));

		return withinTolerance;
	}

	public void refreshTunables() {
		this.controlConfig
				.kP(kP.get())
				.kI(kI.get())
				.kD(kD.get())
				.kS(kS.get())
				.kV(kV.get())
				.kA(kA.get());
		io.setParams(controlConfig);
	}

	public void runState() {
		if (state == RollerStates.IDLE) {
			/*
			 * IDLE should not brake the motor (PID will send negative volts when slowing
			 * down, which can cause some unneeded stress on motors and whatnot)
			 * the STOP mode will send negative voltage, IDLE sends zero voltage
			 */
			io.setVoltage(0);
		} else {
			AngularVelocity desiredVelocity = getTargetVelocity();

			if (implementation.config.profiled) {
				io.setVelocityProfiled(desiredVelocity, getMaxAcceleration());
			} else {
				io.setVelocity(desiredVelocity);
			}
		}
	}

	/** Log the data from each of the motors */
	public void logData() {
		String basePrefix = "Roller/" + implementation.toString();

		Logger.processInputs(basePrefix + "/Data", data);

		Logger.recordOutput(basePrefix + "/State", state.toString());

		Logger.recordOutput(basePrefix + "/TargetVelocity", getTargetVelocity());
		Logger.recordOutput(basePrefix + "/Velocity", getVelocity());
		Logger.recordOutput(basePrefix + "/Acceleration", data.accel);

		Logger.recordOutput(basePrefix + "/AppliedVolts", data.appliedVolts);
		Logger.recordOutput(basePrefix + "/CurrentAmps", data.supplyCurrentAmps);
		Logger.recordOutput(basePrefix + "/StatorCurrentAmps", data.statorCurrentAmps);

		Logger.recordOutput(basePrefix + "/IsStableState", isStableState());

		Logger.recordOutput(
				basePrefix + "/currentCommand",
				this.getCurrentCommand() == null ? "None" : this.getCurrentCommand().getName());
	}

	/** Periodic function to update data, sim, log, and run the rollers */
	@Override
	public void periodic() {
		refreshTunables();

		io.updateData();

		logData();

		if (useTunableVoltage.get()) {
			io.setVoltage(MiscUtils.voltageClamp(tunableVoltage.get()));
		} else {
			runState();
		}

		LoggedTracer.record("Roller/" + implementation.toString());
	}
}
