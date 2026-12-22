package frc.robot.subsystems.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.config.RobotConfig.RobotType;
import frc.robot.config.VisionConfig.Cameras;
import frc.robot.config.VisionConfig.Rejection;
import frc.robot.config.VisionConfig.StdDevs;
import frc.robot.subsystems.vision.VisionIO.VisionData;
import frc.robot.subsystems.vision.VisionIO.VisionEstimate;
import frc.robot.subsystems.vision.real.Photonvision;
import frc.robot.subsystems.vision.sim.PhotonvisionSim;
import frc.robot.utils.LoggedTracer;
import frc.robot.utils.MiscUtils;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

import com.fasterxml.jackson.core.format.InputAccessor.Std;

/**
 * Subsystem for vision with PhotonVision to detect AprilTags and do pose
 * estimation
 */
public class Vision extends SubsystemBase {
    private final VisionIO io;
    private final VisionDataAutoLogged data = new VisionDataAutoLogged();

    private boolean isEnabled = true;

    public Vision() {
        if (MiscUtils.getRobotType() == RobotType.REAL) {
            io = new Photonvision(data);
        } else {
            io = new PhotonvisionSim(data);
        }
    }

    public void setIsEnabled(boolean isEnabled) {
        this.isEnabled = isEnabled;
    }

    // getters

    public VisionData getData() {
        return data;
    }

    public Optional<Pose3d> getRobotPoseFromTag(int tagId, int cameraIndex) {
        return io.getRobotPoseFromTag(tagId, cameraIndex);
    }

    // either accepted std devs or rejection reason
    private record StdDevResult(Matrix<N3, N1> stdDevs, String rejectionReason) {
        static StdDevResult accepted(Matrix<N3, N1> stdDevs) {
            return new StdDevResult(stdDevs, null);
        }

        static StdDevResult rejected(String reason) {
            return new StdDevResult(null, reason);
        }

        boolean isRejected() {
            return stdDevs == null;
        }
    }

    private StdDevResult getStdDevs(VisionEstimate estimate) {
        int tagCount = estimate.tagsUsed().length;
        double[] distances = estimate.tagDistances();
        double[] ambiguities = estimate.ambiguity();
        Pose3d pose = estimate.estimatedPose();

        if (tagCount == 0 || distances.length == 0 || ambiguities.length == 0) {
            return StdDevResult.rejected("No tags in estimate");
        }

        double avgDistance = average(distances);
        double avgAmbiguity = average(ambiguities);

        if (avgDistance > Rejection.MAX_TAG_DISTANCE_METERS) {
            return StdDevResult.rejected(
                    "Avg tag distance " + String.format("%.2f", avgDistance) + " m exceeds max "
                            + Rejection.MAX_TAG_DISTANCE_METERS + " m");
        }

        double ambiguityLimit = estimate.isMultiTag() ? Rejection.MAX_AMBIGUITY_MULTI_TAG
                : Rejection.MAX_AMBIGUITY_SINGLE_TAG;
        if (avgAmbiguity > ambiguityLimit) {
            return StdDevResult.rejected(
                    "Avg ambiguity " + String.format("%.3f", avgAmbiguity) + " exceeds limit " + ambiguityLimit
                            + (estimate.isMultiTag() ? " (multi-tag)" : " (single-tag)"));
        }

        if (Math.abs(pose.getZ()) > Rejection.MAX_Z_ERROR_METERS) {
            return StdDevResult.rejected(
                    "Pose Z " + String.format("%.2f", pose.getZ()) + " m exceeds ground tolerance "
                            + Rejection.MAX_Z_ERROR_METERS + " m");
        }

        double margin = Rejection.FIELD_BORDER_MARGIN_METERS;
        if (pose.getX() < -margin
                || pose.getX() > Rejection.FIELD_LENGTH_METERS + margin
                || pose.getY() < -margin
                || pose.getY() > Rejection.FIELD_WIDTH_METERS + margin) {
            return StdDevResult.rejected(
                    "Pose (" + String.format("%.2f", pose.getX()) + ", " + String.format("%.2f", pose.getY())
                            + ") is outside field bounds");
        }

        return StdDevResult.accepted(scaleStdDevs(avgDistance, avgAmbiguity, tagCount, estimate.cameraIndex()));
    }

    private static double average(double[] values) {
        double sum = 0;
        for (double v : values) {
            sum += v;
        }
        return sum / values.length;
    }

    private static Matrix<N3, N1> scaleStdDevs(double avgDistance, double avgAmbiguity, int tagCount, int cameraIndex) {

        double ambiguityMultiplier = 1.0 + (avgAmbiguity * StdDevs.AMBIGUITY_SCALE);

        double xyStdDev = StdDevs.XY_STDDEV_COEFFICIENT
                * Math.pow(avgDistance, 2.0) / Math.pow(tagCount, 2.0)
                * StdDevs.CAMERA_FACTORS[cameraIndex];
        double thetaStdDev = tagCount > 1 ? StdDevs.THETA_STDDEV_COEFFICIENT
                * Math.pow(avgDistance, 2.0) / Math.pow(tagCount, 2.0)
                * StdDevs.CAMERA_FACTORS[cameraIndex]
                : Double.POSITIVE_INFINITY;

        //multiply by ambiguity multiplier later if needed during testing
        return VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev);
    }

    private void updatePoseEstimation() {
        for (VisionEstimate estimate : io.getLatestEstimates()) {
            String prefix = "Vision/Camera " + estimate.cameraIndex();
            logEstimate(prefix + "/RawEstimate", estimate);

            StdDevResult result = getStdDevs(estimate);
            Logger.recordOutput(prefix + "/Rejected", result.isRejected());
            if (result.isRejected()) {
                Logger.recordOutput(prefix + "/RejectedReason", result.rejectionReason());
                continue;
            }

            logEstimate(prefix + "/VisionEstimate", estimate);
            Logger.recordOutput(prefix + "/VisionEstimate/TagPoses", getTagPoses(estimate.tagsUsed()));

            Robot.swerve.addVisionMeasurement(
                    estimate.estimatedPose().toPose2d(), estimate.timestampSeconds(), result.stdDevs());
        }
    }

    private static void logEstimate(String prefix, VisionEstimate estimate) {
        Logger.recordOutput(prefix + "/EstimatedPose", estimate.estimatedPose());
        Logger.recordOutput(prefix + "/TimestampSeconds", estimate.timestampSeconds());
        Logger.recordOutput(prefix + "/TagsUsed", estimate.tagsUsed());
        Logger.recordOutput(prefix + "/TagDistances", estimate.tagDistances());
        Logger.recordOutput(prefix + "/Ambiguity", estimate.ambiguity());
        Logger.recordOutput(prefix + "/IsMultiTag", estimate.isMultiTag());
    }

    // for vision target line rendering
    // idk how useful this is but it looks auraful in advantagescope
    private static Pose3d[] getTagPoses(int[] tagIds) {
        Pose3d[] poses = new Pose3d[tagIds.length];
        for (int i = 0; i < tagIds.length; i++) {
            poses[i] = Cameras.APRILTAG_FIELD.getTagPose(tagIds[i]).orElse(new Pose3d());
        }
        return poses;
    }

    @Override
    public void periodic() {
        if (isEnabled) {
            try {
                io.updateData();
                updatePoseEstimation();
            } catch (Exception e) {
                DriverStation.reportError("Vision error: " + e, e.getStackTrace());
            }
        }

        logData();
        LoggedTracer.record("Vision");
    }

    private void logData() {
        Logger.processInputs("Vision", data);

        for (int i = 0; i < data.numCameras; i++) {
            String prefix = "Vision/Camera " + i;
            Logger.recordOutput(prefix + "/Connected", data.connected[i]);
            Logger.recordOutput(prefix + "/HasTarget", data.hasTarget[i]);
            Logger.recordOutput(prefix + "/TargetCount", data.targetCount[i]);
        }
    }
}
