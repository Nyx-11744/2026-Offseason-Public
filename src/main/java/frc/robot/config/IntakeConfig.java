package frc.robot.config;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfigBuilder;

public class IntakeConfig {
    public static class IntakeSpec {
        public static final Distance INTAKE_ARM_LENGTH = Centimeters.of(38.7);
        public static final Mass INTAKE_ARM_MASS = Pounds.of(6.847);

        public static final double INTAKE_ARM_MOI = INTAKE_ARM_MASS.in(Kilograms) * INTAKE_ARM_LENGTH.in(Meters)
                * INTAKE_ARM_LENGTH.in(Meters);

        public static final Angle MIN_ANGLE = Radians.of(-0.08);
        public static final Angle MAX_ANGLE = Radians.of(1.77);
        public static final Angle SHUFFLE_ANGLE = MIN_ANGLE.plus(Degrees.of(45));
        public static final double SHUFFLE_INTERVAL = 0.75; // seconds
        public static final double GEARING = 37.2;
        public static final boolean SIMULATE_GRAVITY = true;

        public static final boolean INVERTED = true;
    }

    public static class IntakeControl {
        public static double MAX_VELOCITY = 2.5;
        public static double MAX_ACCEL = 25;
        public static final Angle ANGLE_TOLERANCE = Degrees.of(1);
        public static final AngularVelocity ANGULAR_VELOCITY_TOLERANCE = DegreesPerSecond.of(1);
        public static final NeutralModeValue NEUTRAL_MODE = NeutralModeValue.Brake;

        public static final Current STATOR_CURRENT_LIMIT = Amps.of(40);
        public static final Current SUPPLY_CURRENT_LIMIT = Amps.of(40);
        

        public static MiscUtils.ControlConfigBuilder CONTROL_CONFIG = new ControlConfigBuilder()
                .kG(0.38, 0.81)
                .kP(300, 2.8)
                .kI(1.0, 0.0)
                .kD(0.4, 0.06)
                .kS(0.02, 0.03)
                .kV(5.2, 4.46)
                .kA(0.1, 0.16);
    }

    public static enum IntakeStates {
        STOW(IntakeSpec.MAX_ANGLE),
        DEPLOYED(IntakeSpec.MIN_ANGLE),
        SHUFFLE_HIGH(IntakeSpec.SHUFFLE_ANGLE);

        public Angle angle;

        private IntakeStates(Angle angle) {
            this.angle = angle;
        }

        public Angle getAngle() {
            return this.angle;
        }
    }
}
