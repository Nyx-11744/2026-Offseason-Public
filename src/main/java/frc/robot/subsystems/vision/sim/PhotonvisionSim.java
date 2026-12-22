package frc.robot.subsystems.vision.sim;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Robot;
import frc.robot.config.VisionConfig;
import frc.robot.subsystems.vision.EstimationUtils;
import frc.robot.subsystems.vision.VisionDataAutoLogged;
import frc.robot.subsystems.vision.VisionIO;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;

/** 
 * Sim implementation of VisionIO
 */
public class PhotonvisionSim implements VisionIO {
    private final VisionDataAutoLogged data;
    private final int numCameras = VisionConfig.Cameras.CAMERA_NAMES.length;

    private final PhotonCamera[] cameras = new PhotonCamera[numCameras];
    private final PhotonPoseEstimator[] poseEstimators = new PhotonPoseEstimator[numCameras];
    private final VisionSystemSim visionSim = new VisionSystemSim("main");

    // Latest unread results per camera, kept around for getRobotPoseFromTag queries.
    @SuppressWarnings("unchecked")
    private final List<PhotonPipelineResult>[] latestResults = new List[numCameras];

    private List<VisionEstimate> latestEstimates = new ArrayList<>();

    public PhotonvisionSim(VisionDataAutoLogged data) {
        this.data = data;
        data.numCameras = numCameras;
        data.connected = new boolean[numCameras];
        data.hasTarget = new boolean[numCameras];
        data.latestTimestampSeconds = new double[numCameras];
        data.targetCount = new int[numCameras];

        visionSim.addAprilTags(VisionConfig.Cameras.APRILTAG_FIELD);
        SimCameraProperties cameraProperties = buildSimCameraProperties();

        for (int i = 0; i < numCameras; i++) {
            cameras[i] = new PhotonCamera(VisionConfig.Cameras.CAMERA_NAMES[i]);
            poseEstimators[i] =
                new PhotonPoseEstimator(VisionConfig.Cameras.APRILTAG_FIELD, VisionConfig.Cameras.CAMERA_OFFSETS[i]);
            latestResults[i] = new ArrayList<>();

            PhotonCameraSim cameraSim = new PhotonCameraSim(cameras[i], cameraProperties);
            cameraSim.enableDrawWireframe(true);
            cameraSim.enableRawStream(true);
            cameraSim.enableProcessedStream(true);
            visionSim.addCamera(cameraSim, VisionConfig.Cameras.CAMERA_OFFSETS[i]);
        }
    }

    private static SimCameraProperties buildSimCameraProperties() {
        return new SimCameraProperties()
            .setCalibration(
                VisionConfig.SimCamera.RESOLUTION_WIDTH_PX,
                VisionConfig.SimCamera.RESOLUTION_HEIGHT_PX,
                Rotation2d.fromDegrees(VisionConfig.SimCamera.FOV_DEGREES))
            .setCalibError(VisionConfig.SimCamera.CALIB_ERROR_PX, VisionConfig.SimCamera.CALIB_ERROR_STD_DEV_PX)
            .setFPS(VisionConfig.SimCamera.FPS)
            .setAvgLatencyMs(VisionConfig.SimCamera.AVG_LATENCY_MS)
            .setLatencyStdDevMs(VisionConfig.SimCamera.LATENCY_STD_DEV_MS);
    }

    @Override
    public void updateData() {
        visionSim.update(Robot.swerve.getPose());
        latestEstimates.clear();

        for (int i = 0; i < numCameras; i++) {
            data.connected[i] = cameras[i].isConnected();

            List<PhotonPipelineResult> results = cameras[i].getAllUnreadResults();
            latestResults[i] = results;
            updateTargetData(i, results);

            if (!results.isEmpty()) {
                poseEstimators[i].addHeadingData(Timer.getTimestamp(), Robot.swerve.getPose().getRotation());
            }

            latestEstimates.addAll(EstimationUtils.buildEstimates(i, results, poseEstimators[i]));
        }

        Logger.recordOutput("Vision/LatestEstimatesSize", latestEstimates.size());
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
