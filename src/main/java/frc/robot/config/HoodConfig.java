package frc.robot.config;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.*;
import frc.robot.utils.MiscUtils;

public class HoodConfig {
    public static class HoodSpecs {
        public static final double GEARING = 91.875;

        public static final Distance HOOD_LENGTH = Centimeters.of(38.7);
        public static final Mass HOOD_MASS = Pounds.of(6.847);

        public static final double HOOD_MOI =
            HOOD_MASS.in(Kilograms) * HOOD_LENGTH.in(Meters) * HOOD_LENGTH.in(Meters);

        // from the horizontal
        public static final Angle MIN_ANGLE = Radians.of(0.261799);
        public static final Angle MAX_ANGLE = Radians.of(0.73);

        public static final boolean SIMULATE_GRAVITY = true;
        public static final boolean IS_INVERTED = true;
    }
    
        
    public static class HoodControl {

        public static final NeutralModeValue BRAKE_MODE = NeutralModeValue.Brake;
        public static final Angle POSITION_TOLERANCE = Degrees.of(1.5);
        public static final AngularVelocity VELOCITY_TOLERANCE = DegreesPerSecond.of(0.5);
        public static final NeutralModeValue NeutralMode = NeutralModeValue.Brake;
        public static final Voltage HOMING_VOLTAGE = Volts.of(-0.5);
        public static final AngularVelocity HOMING_VELOCITY_MARGIN = DegreesPerSecond.of(0.5);

        public static final Current STATOR_CURRENT_LIMIT = Amps.of(40);
        public static final Current SUPPLY_CURRENT_LIMIT = Amps.of(40);
    
        public static final MiscUtils.ControlConfigBuilder CONTROL_CONFIG =
            new MiscUtils.ControlConfigBuilder()
                .kG(0)
                .kP(86, 10)
                .kI(0)
                .kD(4, 0)
                .kS(0);
    }

    public enum HoodStates {
        STOW(HoodSpecs.MIN_ANGLE),
        PASS(Radians.of(0.7)),

        FALLBACK_HUB_SHOT(Radians.of(0.35)),
        
        AUTOAIM(null);

        public final Angle angle;

        private HoodStates(Angle s_angle) { 
            this.angle = s_angle;
        }
    }
}