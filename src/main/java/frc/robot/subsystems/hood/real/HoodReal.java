package frc.robot.subsystems.hood.real;

import static edu.wpi.first.units.Units.*;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.config.HoodConfig.HoodSpecs;
import frc.robot.config.HoodConfig;
import frc.robot.config.RobotConfig;
import frc.robot.config.RobotConfig.CAN;
import frc.robot.config.HoodConfig.HoodControl;
import frc.robot.subsystems.hood.HoodDataAutoLogged;
import frc.robot.subsystems.hood.HoodIO;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.TalonWrapper;
import frc.robot.utils.MiscUtils.ControlConfig;
import com.ctre.phoenix6.signals.NeutralModeValue;

/**
 * TalonFX real implementation of the hood subsystem
 */
public class HoodReal implements HoodIO {
    public final HoodDataAutoLogged data;
    public final TalonWrapper hoodMotor;

    private Angle targetRad = Radians.of(0.0);

    public HoodReal(HoodDataAutoLogged hoodData) {
        data = hoodData;

        hoodMotor = TalonWrapper.of(CAN.HOOD_ID, RobotConfig.CAN.CANIVORE_BUS_NAME);
        hoodMotor
                .setGearRatio(HoodSpecs.GEARING)
                .setInverted(HoodSpecs.IS_INVERTED)
                .setBrakeMode(HoodControl.NeutralMode)
                .setParams(HoodControl.CONTROL_CONFIG.get())
                .setArbitraryFF(this::calcKgKs);
    }

    @Override
    public void setVoltage(double volts) {
        double clampedVolts = MiscUtils.voltageClamp(volts);
        hoodMotor.setVoltage(clampedVolts);
    }

    @Override
    public void setPosition(Angle position) {
        targetRad = position;
        hoodMotor.setPositionPID(position);
    }

    @Override
    public void setBrakeMode(NeutralModeValue idleMode) {
        hoodMotor.setBrakeMode(idleMode);
    }

    @Override
    public void setEncoderPosition(Angle position) {
        hoodMotor.setPosition(position);
    }

    @Override
    public void setConfig(ControlConfig config) {
        hoodMotor.setParams(config);
    }

    @Override
    public void updateData() {
        data.angle = hoodMotor.getPosition();

        data.velocity = hoodMotor.getVelocity();
        data.accel = hoodMotor.getAcceleration();
        data.appliedVolts = hoodMotor.getAppliedVolts().in(Volts);
        data.supplyCurrentAmps = hoodMotor.getCurrent().in(Amps);
        data.statorCurrentAmps = hoodMotor.getStatorCurrent().in(Amps);
        data.motorTemp = hoodMotor.getTemperature();
    }

    private Voltage calcKgKs() {
        double current = hoodMotor.getPosition().in(Radians);
        double error = targetRad.in(Radians) - current;

        double up = 0.5085 - 0.1437 * current;
        double down = -0.2715 + 0.0449 * current;

         if (error > HoodConfig.HoodControl.POSITION_TOLERANCE.in(Radians))
             return Volts.of(up);
        else if (error < -HoodConfig.HoodControl.POSITION_TOLERANCE.in(Radians))
           return Volts.of(down);
        else
            return Volts.of(0);
    }
}