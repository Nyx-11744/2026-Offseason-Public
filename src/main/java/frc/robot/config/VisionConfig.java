package frc.robot.config;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N3;
import java.util.List;

public class VisionConfig {
    public static class Cameras {
        public static final String[] CAMERA_NAMES = { "frontLeft", "frontRight", "left", "right" };

        public static final AprilTagFieldLayout APRILTAG_FIELD = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

        // some notes so its easier for biocore ig
        // for translation +X is forward +Y is left +Z is up
        // for rotation +X tilts right side down +Y tilts down and +Z turns to the left
        public static final Transform3d[] CAMERA_OFFSETS = {
            // front left
            new Transform3d(
                new Translation3d(Inches.of(12.88), Inches.of(6.5625), Inches.of(13.85)),
                new Rotation3d(Degrees.of(0), Degrees.of(-15), Degrees.of(0))),

            // front right
            new Transform3d(
                new Translation3d(Inches.of(12.88), Inches.of(-6.5625), Inches.of(13.85)),
                new Rotation3d(Degrees.of(0), Degrees.of(-15), Degrees.of(0))),

            // left (side cam)
            new Transform3d(
                new Translation3d(Inches.of(2.1), Inches.of(13.387), Inches.of(7.032)),
                new Rotation3d(Degrees.of(0), Degrees.of(-15), Degrees.of(90))),

            // right (side cam)
            new Transform3d(
                new Translation3d(Inches.of(2.1), Inches.of(-13.387), Inches.of(7.032)),
                new Rotation3d(Degrees.of(0), Degrees.of(-15), Degrees.of(-90))),
        };
    }

    public static class SimCamera {
        public static final int RESOLUTION_WIDTH_PX = 800;
        public static final int RESOLUTION_HEIGHT_PX = 600;
        public static final double FOV_DEGREES = 70;

        public static final double CALIB_ERROR_PX = 0.035;
        public static final double CALIB_ERROR_STD_DEV_PX = 0.01;

        public static final double FPS = 75;
        public static final double AVG_LATENCY_MS = 50;
        public static final double LATENCY_STD_DEV_MS = 15;
    }

    public static class Rejection {
        public static final double MAX_AMBIGUITY_SINGLE_TAG = 0.2;
        public static final double MAX_AMBIGUITY_MULTI_TAG = 0.35;
        public static final double MAX_TAG_DISTANCE_METERS = 6.0;

        // max dev from the ground
        public static final double MAX_Z_ERROR_METERS = Inches.of(10).in(Meters);
        public static final double FIELD_BORDER_MARGIN_METERS = 0.5;

        public static final double FIELD_LENGTH_METERS = Cameras.APRILTAG_FIELD.getFieldLength();
        public static final double FIELD_WIDTH_METERS = Cameras.APRILTAG_FIELD.getFieldWidth();
    }

    public static class StdDevs {
        public static final double AMBIGUITY_SCALE = 3.0;

        public static final double XY_STDDEV_COEFFICIENT = 0.01;
        public static final double THETA_STDDEV_COEFFICIENT = 0.03;

        public static final double[] CAMERA_FACTORS = { 1.0, 1.0, 1.0, 1.0 };
    }
}
