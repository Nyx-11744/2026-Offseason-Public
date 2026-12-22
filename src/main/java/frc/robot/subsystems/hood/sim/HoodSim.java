package frc.robot.subsystems.hood.sim;

import static edu.wpi.first.units.Units.*;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.config.HoodConfig.HoodControl;
import frc.robot.config.HoodConfig.HoodSpecs;
import frc.robot.config.RobotConfig;
import frc.robot.config.RobotConfig.CAN;
import frc.robot.subsystems.hood.HoodDataAutoLogged;
import frc.robot.subsystems.hood.HoodIO;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TalonWrapper;

/**
 * Simulated implementation of the hood subsystem
 */
public class HoodSim implements HoodIO {
    public final HoodDataAutoLogged data;
    public final TalonWrapper hoodMotor;

    private final SingleJointedArmSim hoodSim = new SingleJointedArmSim(
            DCMotor.getKrakenX44(1),
            HoodSpecs.GEARING,
            HoodSpecs.HOOD_MOI,
            HoodSpecs.HOOD_LENGTH.in(Meters),
            HoodSpecs.MIN_ANGLE.in(Radians),
            HoodSpecs.MAX_ANGLE.in(Radians),
            HoodSpecs.SIMULATE_GRAVITY,
            HoodSpecs.MIN_ANGLE.in(Radians));

    public HoodSim(HoodDataAutoLogged hoodData) {
        data = hoodData;

        hoodMotor = TalonWrapper.of(CAN.HOOD_ID, RobotConfig.CAN.CANIVORE_BUS_NAME);
        hoodMotor
                .setGearRatio(HoodSpecs.GEARING)
                .setBrakeMode(HoodControl.NeutralMode)
                .setParams(HoodControl.CONTROL_CONFIG.get());

        hoodMotor.setGravityCompType(GravityTypeValue.Arm_Cosine);

        hoodMotor.getSimState().setRawRotorPosition(Radians.of(hoodSim.getAngleRads() * HoodSpecs.GEARING));

    }

    @Override
    public boolean requiresHoming() {
        return false;
    }

    @Override
    public void setVoltage(double volts) {
        double clampedVolts = MiscUtils.voltageClamp(volts);
        Logger.recordOutput("Hood/Volts", clampedVolts);
        hoodMotor.setVoltage(clampedVolts);
    }

    @Override
    public void setPosition(Angle position) {
        hoodMotor.setPositionPID(position);
    }

    @Override
    public void setEncoderPosition(Angle position) {
        hoodMotor.setPosition(position);
    }

    @Override
    public void setBrakeMode(NeutralModeValue idleMode) {
        System.out.println("[hoodSim] setBrakeMode() called in sim with no effect");
    }

    @Override
    public void setConfig(ControlConfig cfg) {
        hoodMotor.setParams(cfg);
    }

    @Override
    public void updateData() {
        double deltaT = RobotConfig.General.SUBSYSTEM_LOOP_TIME_S;

        hoodMotor.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
        double motorVolts = hoodMotor.getSimState().getMotorVoltage();

        hoodSim.setInputVoltage(motorVolts);
        hoodSim.update(deltaT);

        // feed motion back into the simstate
        hoodMotor.getSimState().setRawRotorPosition(Radians.of(hoodSim.getAngleRads() * HoodSpecs.GEARING));
        hoodMotor.getSimState()
                .setRotorVelocity(RadiansPerSecond.of(hoodSim.getVelocityRadPerSec() * HoodSpecs.GEARING));

        data.angle = hoodMotor.getPosition();
        data.velocity = hoodMotor.getVelocity();
        data.accel = hoodMotor.getAcceleration();
        data.appliedVolts = motorVolts;
        data.supplyCurrentAmps = hoodMotor.getCurrent().in(Amps);
        data.statorCurrentAmps = hoodMotor.getStatorCurrent().in(Amps);
    }
}