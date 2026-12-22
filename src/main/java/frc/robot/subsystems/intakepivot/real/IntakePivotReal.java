package frc.robot.subsystems.intakepivot.real;

import static edu.wpi.first.units.Units.*;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.config.IntakeConfig;
import frc.robot.config.IntakeConfig.IntakeControl;
import frc.robot.config.IntakeConfig.IntakeSpec;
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
public class IntakePivotReal implements IntakePivotIO {
    private final IntakePivotDataAutoLogged data;
    private final TalonWrapper intakeMotor;

    public IntakePivotReal(IntakePivotDataAutoLogged data) {
        this.data = data;

        intakeMotor = TalonWrapper.of(CAN.INTAKE_ARM_MOTOR_ID, RobotConfig.CAN.CANIVORE_BUS_NAME);

        intakeMotor
                .setGearRatio(IntakeConfig.IntakeSpec.GEARING)
                .setBrakeMode(IntakeControl.NEUTRAL_MODE)
                .setParams(IntakeControl.CONTROL_CONFIG.get())
                .setInverted(IntakeSpec.INVERTED);

        intakeMotor.setGravityCompType(GravityTypeValue.Arm_Cosine);
        intakeMotor.setPosition(IntakeConfig.IntakeStates.STOW.getAngle());

        intakeMotor.setStatorCurrentLimit(IntakeControl.STATOR_CURRENT_LIMIT.in(Amps));
        intakeMotor.setSupplyCurrentLimit(IntakeControl.SUPPLY_CURRENT_LIMIT.in(Amps));
    }

    @Override
    public void setVoltage(double volts) {
        this.intakeMotor.setVoltage(MiscUtils.voltageClamp(volts));
        this.data.appliedVolts = MiscUtils.voltageClamp(volts);
    }

    @Override
    public void setMotorIdleMode(NeutralModeValue idleMode) {
        intakeMotor.setBrakeMode(idleMode);
    }

    @Override
    public void updateData() {
        data.angle = this.intakeMotor.getPosition();
        data.appliedVolts = this.intakeMotor.getAppliedVolts().in(Volts);
        data.velocity = intakeMotor.getVelocity();
        data.accel = this.intakeMotor.getAcceleration();
        data.currentAmps = this.intakeMotor.getCurrent().in(Amps);

        Logger.recordOutput("intakepivot/Desired Velocity RadperSec", Units.rotationsToRadians(intakeMotor.getTalon().getClosedLoopReferenceSlope().getValueAsDouble()));
    }

    @Override
    public void setConfig(ControlConfig cfg) {
        this.intakeMotor.setParams(cfg);
    }

    @Override
    public void setPosition(Angle position) {
        intakeMotor.setPositionMotionMagic(position);
    }

    @Override
    public void setMotionMagicConstraints(AngularVelocity maxVelocity, AngularAcceleration maxAcceleration) {
        intakeMotor.configureMotionMagic(maxVelocity, maxAcceleration);
    }
}
