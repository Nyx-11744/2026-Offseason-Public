package frc.robot.subsystems.vision.real;

import edu.wpi.first.math.geometry.Pose3d;
import frc.robot.config.VisionConfig;
import frc.robot.subsystems.vision.EstimationUtils;
import frc.robot.subsystems.vision.VisionDataAutoLogged;
import frc.robot.subsystems.vision.VisionIO;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;

/** 
 * Real implementation of VisionIO 
 */
public class Photonvision implements VisionIO {
    private final VisionDataAutoLogged data;
    private final int numCameras = VisionConfig.Cameras.CAMERA_NAMES.length;

    private final PhotonCamera[] cameras = new PhotonCamera[numCameras];
    private final PhotonPoseEstimator[] poseEstimators = new PhotonPoseEstimator[numCameras];

    @SuppressWarnings("unchecked")
    private final List<PhotonPipelineResult>[] latestResults = new List[numCameras];

    private List<VisionEstimate> latestEstimates = new ArrayList<>();

    public Photonvision(VisionDataAutoLogged data) {
        this.data = data;
        data.numCameras = numCameras;
        data.connected = new boolean[numCameras];
        data.hasTarget = new boolean[numCameras];
        data.latestTimestampSeconds = new double[numCameras];
        data.targetCount = new int[numCameras];

        for (int i = 0; i < numCameras; i++) {
            cameras[i] = new PhotonCamera(VisionConfig.Cameras.CAMERA_NAMES[i]);
            poseEstimators[i] =
                new PhotonPoseEstimator(VisionConfig.Cameras.APRILTAG_FIELD, VisionConfig.Cameras.CAMERA_OFFSETS[i]);
            latestResults[i] = new ArrayList<>();
        }
    }

    @Override
    public void updateData() {
        latestEstimates.clear();

        for (int i = 0; i < numCameras; i++) {
            data.connected[i] = cameras[i].isConnected();

            List<PhotonPipelineResult> results = cameras[i].getAllUnreadResults();
            latestResults[i] = results;
            updateTargetData(i, results);

            latestEstimates.addAll(EstimationUtils.buildEstimates(i, results, poseEstimators[i]));
        }
    }

    private void updateTargetData(int cameraIndex, List<PhotonPipelineResult> results) {
        if (results.isEmpty()) {
            data.hasTarget[cameraIndex] = false;
            data.targetCount[cameraIndex] = 0;
            data.latestTimestampSeconds[cameraIndex] = 0;
            return;
        }

        PhotonPipelineResult latest = results.get(results.size() - 1);
        data.hasTarget[cameraIndex] = latest.hasTargets();
        data.targetCount[cameraIndex] = latest.getTargets().size();
        data.latestTimestampSeconds[cameraIndex] = latest.getTimestampSeconds();
    }

    @Override
    public List<VisionEstimate> getLatestEstimates() {
        return latestEstimates;
    }

    @Override
    public Optional<Pose3d> getRobotPoseFromTag(int tagId, int cameraIndex) {
        if (cameraIndex < 0 || cameraIndex >= numCameras) {
            return Optional.empty();
        }

        return EstimationUtils.getRobotPoseFromTag(
            tagId, latestResults[cameraIndex], VisionConfig.Cameras.CAMERA_OFFSETS[cameraIndex]);
    }
}
