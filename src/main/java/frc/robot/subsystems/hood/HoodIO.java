package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.*;
import frc.robot.utils.MiscUtils.ControlConfig;

import org.littletonrobotics.junction.AutoLog;

import com.ctre.phoenix6.signals.NeutralModeValue;

/**
 * IO interface to abstract our hood subsystem
 */
public interface HoodIO {
    @AutoLog
    public static class HoodData {
        public Angle angle = Degrees.of(0);
        public AngularVelocity velocity = RadiansPerSecond.of(0.0);
        public AngularAcceleration accel = RadiansPerSecondPerSecond.of(0.0);
        public double appliedVolts = 0.0;
        public double supplyCurrentAmps = 0.0;
        public double statorCurrentAmps = 0.0;
        public Temperature motorTemp = Celsius.of(0);
    }

    public void setVoltage(double volts);

    public void setPosition(Angle position);

    public void setBrakeMode(NeutralModeValue idleMode);

    public void setConfig(ControlConfig config);

    public void updateData();

    public default boolean requiresHoming() {
        return true;
    }

    public void setEncoderPosition(Angle position);
}
