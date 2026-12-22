package frc.robot.subsystems.intakepivot.sim;

import static edu.wpi.first.units.Units.*;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.config.IntakeConfig;
import frc.robot.config.IntakeConfig.IntakeControl;
import frc.robot.config.RobotConfig;
import frc.robot.config.RobotConfig.CAN;
import frc.robot.subsystems.intakepivot.IntakePivotDataAutoLogged;
import frc.robot.subsystems.intakepivot.IntakePivotIO;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TalonWrapper;

/** 
 * Implementation of the IO for simulated intake pivots
*/
public class IntakePivotSim implements IntakePivotIO {
    private final IntakePivotDataAutoLogged data;
    private final TalonWrapper arm;

    private final SingleJointedArmSim armSim = new SingleJointedArmSim(
            DCMotor.getKrakenX60(1),
            IntakeConfig.IntakeSpec.GEARING,
            IntakeConfig.IntakeSpec.INTAKE_ARM_MOI,
            IntakeConfig.IntakeSpec.INTAKE_ARM_LENGTH.in(Meters),
            IntakeConfig.IntakeSpec.MIN_ANGLE.in(Radians),
            IntakeConfig.IntakeSpec.MAX_ANGLE.in(Radians),
            IntakeConfig.IntakeSpec.SIMULATE_GRAVITY,
            IntakeConfig.IntakeStates.STOW.getAngle().in(Radians));

    public IntakePivotSim(IntakePivotDataAutoLogged data) {
        this.data = data;

        arm = TalonWrapper.of(CAN.INTAKE_ARM_MOTOR_ID);
        arm.setGearRatio(IntakeConfig.IntakeSpec.GEARING)
                .setBrakeMode(IntakeControl.NEUTRAL_MODE)
                .setParams(IntakeControl.CONTROL_CONFIG.get())
                .setGravityCompType(GravityTypeValue.Arm_Cosine);

        arm.getSimState().setRawRotorPosition(Radians.of(armSim.getAngleRads() * IntakeConfig.IntakeSpec.GEARING));
    }

    @Override
    public void updateData() {
        double dt = RobotConfig.General.SUBSYSTEM_LOOP_TIME_S;

        arm.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
        double motorVolts = arm.getSimState().getMotorVoltage();

        armSim.setInputVoltage(motorVolts);
        armSim.update(dt);

        arm.getSimState().setRawRotorPosition(Radians.of(armSim.getAngleRads() * IntakeConfig.IntakeSpec.GEARING));
        arm.getSimState()
                .setRotorVelocity(RadiansPerSecond.of(armSim.getVelocityRadPerSec() * IntakeConfig.IntakeSpec.GEARING));

        data.angle = arm.getPosition();
        data.velocity = arm.getVelocity();
        data.accel = arm.getAcceleration();
        data.appliedVolts = motorVolts;
        data.currentAmps = arm.getCurrent().in(Amps);

        Logger.recordOutput("intakepivot/Desired Velocity RadperSec", Units.rotationsToRadians(arm.getTalon().getClosedLoopReferenceSlope().getValueAsDouble()));
    

    }

    @Override
    public void setPosition(Angle position) {
        arm.setPositionMotionMagic(position);
    }

    @Override
    public void setVoltage(double volts) {
        arm.setVoltage(MiscUtils.voltageClamp(volts));
    }

    @Override
    public void setConfig(ControlConfig cfg) {
        arm.setParams(cfg);
    }

    @Override
    public void setMotorIdleMode(NeutralModeValue idleMode) {
        arm.setBrakeMode(idleMode);
    }

    @Override
    public void setMotionMagicConstraints(AngularVelocity maxVelocity, AngularAcceleration maxAcceleration) {
        arm.configureMotionMagic(maxVelocity, maxAcceleration);
    }
}