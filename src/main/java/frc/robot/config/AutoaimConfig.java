package frc.robot.config;


import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.Preferences;

public class AutoaimConfig {

    private static double shooterVelocityScale = Preferences.getDouble("AutoaimScalar", 1.00);

    public static double getShooterVelocityScale() {
        return shooterVelocityScale;
    }

    public static void setShooterVelocityScale(double scale) {
        Preferences.setDouble("AutoaimScalar", scale);
        shooterVelocityScale = scale;
    }

    public static class SCORING_LUTS {
        public static final InterpolatingDoubleTreeMap HOOD = new InterpolatingDoubleTreeMap();
        static {
            // distance (meters) ot hood angle (radians)
            HOOD.put(3.32, 0.3);
            HOOD.put(4.17, 0.4);
        }

        public static final InterpolatingDoubleTreeMap SHOOTER = new InterpolatingDoubleTreeMap();
        static {
            // distance (meters) to shooter velocity (rads per sec)
            SHOOTER.put(3.32, 240.0);
            SHOOTER.put(4.17, 250.0);
            // SHOOTER.put(4.96, )

        }

        public static final InterpolatingDoubleTreeMap TOF = new InterpolatingDoubleTreeMap();
        static {
            // distance (meters) -> time of flight (seconds)
            TOF.put(0.0, 0.0);
        }
    }

    public static class PASS_LUTS {

        // hood angle is fixed so thats not here

        public static final InterpolatingDoubleTreeMap SHOOTER = new InterpolatingDoubleTreeMap();
        static {
            // distance (meters) to shooter velocity (rads per sec)
            SHOOTER.put(0.0, 0.0);
        }

        public static final InterpolatingDoubleTreeMap TOF = new InterpolatingDoubleTreeMap();
        static {
            // distance (meters) -> time of flight (seconds)
            TOF.put(0.0, 0.0);
        }
    }
    
}
