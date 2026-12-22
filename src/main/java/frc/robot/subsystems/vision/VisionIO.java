package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.AutoLog;

/** 
 * IO interface for vision, implemented by both real and sim
 */
public interface VisionIO {
    @AutoLog
    public static class VisionData {
        public int numCameras = 1;
        public boolean[] connected = new boolean[numCameras];
        public boolean[] hasTarget = new boolean[numCameras];
        public double[] latestTimestampSeconds = new double[numCameras];
        public int[] targetCount = new int[numCameras];
    }

    // idk if this is the best file to put this but it should work
    public record VisionEstimate(
        Pose3d estimatedPose,
        double timestampSeconds,
        int[] tagsUsed,
        double[] tagDistances,
        double[] ambiguity,
        boolean isMultiTag,
        int cameraIndex) {}

    public void updateData();

    public List<VisionEstimate> getLatestEstimates();

    public Optional<Pose3d> getRobotPoseFromTag(int tagId, int cameraIndex);
}
