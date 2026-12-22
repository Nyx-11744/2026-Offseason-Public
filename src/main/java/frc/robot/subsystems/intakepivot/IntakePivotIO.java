package frc.robot.subsystems.intakepivot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;

import org.littletonrobotics.junction.AutoLog;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.utils.MiscUtils.ControlConfig;

/**
 * IO interface to abstract real/sim intake pivots
 */
public interface IntakePivotIO {
    @AutoLog
    public static class IntakePivotData {
        public Angle angle = Degrees.of(0);
        public AngularVelocity velocity = RadiansPerSecond.of(0.0);
        public AngularAcceleration accel = RadiansPerSecondPerSecond.of(0.0);
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    public void setVoltage(double volts);

    public void setMotorIdleMode(NeutralModeValue idleMode);

    public void updateData();

    public void setConfig(ControlConfig cfg);

    public void setPosition(Angle position);

    public void setMotionMagicConstraints(AngularVelocity maxVelocity, AngularAcceleration maxAcceleration);
}
