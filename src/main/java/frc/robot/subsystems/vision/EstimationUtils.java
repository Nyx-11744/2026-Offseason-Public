package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.config.VisionConfig;
import frc.robot.subsystems.vision.VisionIO.VisionEstimate;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * Shared pose estimation logic used by both the real and sim implementations
 */
public class EstimationUtils {
    private EstimationUtils() {}

    public static List<VisionEstimate> buildEstimates(
        int cameraIndex, List<PhotonPipelineResult> results, PhotonPoseEstimator estimator) {
        
        List<VisionEstimate> estimates = new ArrayList<>();

        for (PhotonPipelineResult result : results) {
            if (!result.hasTargets()) {
                continue;
            }

            Optional<EstimatedRobotPose> poseEstimate = estimator.estimateCoprocMultiTagPose(result);
            if (poseEstimate.isEmpty()) {
                poseEstimate = estimator.estimateLowestAmbiguityPose(result);
            }
            if (poseEstimate.isEmpty()) {
                continue;
            }

            estimates.add(toVisionEstimate(poseEstimate.get(), cameraIndex));
        }

        return estimates;
    }

    private static VisionEstimate toVisionEstimate(EstimatedRobotPose est, int cameraIndex) {
        boolean isMultiTag = est.strategy == PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR;

        int[] tagIds = est.targetsUsed.stream().mapToInt(PhotonTrackedTarget::getFiducialId).toArray();

        double[] tagDistances = est.targetsUsed.stream()
            .mapToDouble(t -> t.getBestCameraToTarget().getTranslation().getNorm())
            .toArray();

        double[] ambiguity =
            est.targetsUsed.stream().mapToDouble(PhotonTrackedTarget::getPoseAmbiguity).toArray();

        return new VisionEstimate(
            est.estimatedPose, est.timestampSeconds, tagIds, tagDistances, ambiguity, isMultiTag, cameraIndex);
    }

    public static Optional<Pose3d> getRobotPoseFromTag(
        int tagId, List<PhotonPipelineResult> latestResults, Transform3d robotToCamera) {
        
            if (latestResults == null || latestResults.isEmpty()) {
            return Optional.empty();
        }

        PhotonPipelineResult latestResult = latestResults.get(latestResults.size() - 1);
        if (!latestResult.hasTargets()) {
            return Optional.empty();
        }

        for (PhotonTrackedTarget target : latestResult.getTargets()) {
            if (target.getFiducialId() != tagId) {
                continue;
            }

            Optional<Pose3d> tagPose = VisionConfig.Cameras.APRILTAG_FIELD.getTagPose(tagId);
            if (tagPose.isEmpty()) {
                return Optional.empty();
            }

            return Optional.of(
                PhotonUtils.estimateFieldToRobotAprilTag(
                    target.getBestCameraToTarget(), tagPose.get(), robotToCamera.inverse()));
        }

        return Optional.empty();
    }
}
