package frc.team670.libs.subsystems;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Timer;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.utils.MustangMath;
import frc.team670.libs.utils.TypeUtils;
import frc.team670.robot.constants.AprilTagConstants;
import frc.team670.robot.constants.DrivetrainConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.photonvision.PhotonCamera;
import org.photonvision.common.hardware.VisionLEDMode;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class VisionCamera {

  public static final List<VisionCamera> allCameras = new ArrayList<>();

  public List<PhotonTrackedTarget> seenTargets = new ArrayList<>();
  public double seenTargetsTimestamp;
  public PhotonTrackedTarget closestTarget = null;

  public Pose2d lastSeenTargetTranslation = new Pose2d();
  public Pose2d robotPosAtLastSeenTarget = new Pose2d();
  public Pose2d robotCentricChangeFromLastTarget = new Pose2d();

  public List<Pose2d> estimatedRobotPoses = new ArrayList<>();

  private List<Integer> allowedTargets;
  private final String name;
  public final Transform3d cameraOffset;
  private final PhotonCamera mCamera;
  private Supplier<List<Integer>> findAllowedTargets;

  public VisionCamera(
      String name, Transform3d cameraOffset, Supplier<List<Integer>> findAllowedTargets) {
    mCamera = new PhotonCamera(name);
    mCamera.setLED(VisionLEDMode.kOff);
    allCameras.add(this);
    this.name = name;
    this.cameraOffset = cameraOffset;
    this.findAllowedTargets = findAllowedTargets;
    this.allowedTargets = findAllowedTargets.get();
  }

  public String getName() {
    return name;
  }

  public boolean isConnected() {
    return mCamera.isConnected();
  }

  public void resetCamera() {
    lastSeenTargetTranslation = null;
    robotPosAtLastSeenTarget = new Pose2d();
    robotCentricChangeFromLastTarget = new Pose2d();
  }

  private PhotonTrackedTarget getLeastRotatedTarget() {
    double bestRotation = 0;
    PhotonTrackedTarget bestTarget = null;

    for (PhotonTrackedTarget target : seenTargets) {
      if (!allowedTargets.contains(target.getFiducialId())) {
        continue;
      }

      double angle =
          Math.abs(target.getBestCameraToTarget().getRotation().toRotation2d().getDegrees());
      if (angle > bestRotation) {
        bestRotation = angle;
        bestTarget = target;
      }

      MustangNotifier.log("Vision/AprilTag" + target.getFiducialId() + "Angle", angle);
    }

    return bestTarget;
  }

  // THIS SHOULD BE CALLED ONLY ONCE PER PERIODIC!!!!
  private void updateSeenAprilTags() {
    seenTargets.clear();
    if (allowedTargets == null || allowedTargets.isEmpty()) {
      allowedTargets = findAllowedTargets.get();
    }

    // THIS SHOULD BE CALLED ONLY ONCE PER PERIODIC!!!!
    List<PhotonPipelineResult> results = mCamera.getAllUnreadResults();

    // TODO: Use the results.getTimeStamp() --> this will rightnow give timestamp of
    // the pi, but we need the roborio timestamp, can be synced through photonvision
    // web ui
    double timeOfResults = Timer.getFPGATimestamp();

    if (results.isEmpty()) {
      return;
    }

    for (PhotonPipelineResult result : results) {

      if (!result.hasTargets()) {
        continue;
      }

      MustangNotifier.log("Vision/TimeDifference", timeOfResults - result.getTimestampSeconds());

      seenTargets = result.getTargets();
      seenTargetsTimestamp = timeOfResults;
      return;
    }
  }

  private void saveTranslationToLastAprilTagDetected(Pose2d currentPose) {
    closestTarget = getLeastRotatedTarget();

    if (closestTarget == null) {
      robotCentricChangeFromLastTarget = currentPose.relativeTo(robotPosAtLastSeenTarget);
      return;
    }

    final Transform3d bestCamToTarget = closestTarget.getBestCameraToTarget();
    lastSeenTargetTranslation = TypeUtils.transform3ToPose2(bestCamToTarget);
    robotPosAtLastSeenTarget = currentPose;
    robotCentricChangeFromLastTarget = new Pose2d();
  }

  private void estimateRobotPoses(Pose2d currentPos) {
    estimatedRobotPoses.clear();

    for (PhotonTrackedTarget target : seenTargets) {
      if (target.getPoseAmbiguity() > 0.25 || !allowedTargets.contains(target.getFiducialId())) {
        continue;
      }

      Transform2d robotCentricDistancesFromCameraToTarget =
          MustangMath.getRobotCentricDistancesFromCameraToApriltag(target);

      Transform2d robotCentricDistancesFromRobotToTarget =
          new Transform2d(
              robotCentricDistancesFromCameraToTarget.getX() + cameraOffset.getX(),
              robotCentricDistancesFromCameraToTarget.getY() + cameraOffset.getY(),
              robotCentricDistancesFromCameraToTarget
                  .getRotation()
                  .plus(cameraOffset.getRotation().toRotation2d()));

      Transform2d distancesFromTarget =
          MustangMath.robotCentricToFieldCentricDelta(
              robotCentricDistancesFromRobotToTarget, currentPos.getRotation());

      Pose2d targetPos = AprilTagConstants.aprilTagPositions.get(target.getFiducialId() - 1);
      MustangNotifier.log("Vision/targetPos", targetPos);

      Pose2d estimatedPose =
          new Pose2d(
              targetPos.getX() - distancesFromTarget.getX(),
              targetPos.getY() - distancesFromTarget.getY(),
              new Rotation2d(
                  targetPos.getRotation().getRadians()
                      - distancesFromTarget.getRotation().getRadians()));
      MustangNotifier.log("Vision/EstimatedPos" + this.getName(), estimatedPose);
      MustangNotifier.log(
          "Vision/DistanceFromReal" + this.getName(),
          MustangMath.distance(currentPos, estimatedPose));
      if (MustangMath.distance(currentPos, estimatedPose)
          < DrivetrainConstants.maxEstimationDeviation) {

        estimatedRobotPoses.add(estimatedPose);
      }
    }
  }

  // THIS SHOULD ONLY BE CALLED ONCE PER PERIODIC!!
  public void cameraPeriodic(SwerveDriveState drivetrainState) {
    updateSeenAprilTags();
    saveTranslationToLastAprilTagDetected(drivetrainState.Pose);
    estimateRobotPoses(drivetrainState.Pose);
  }
}
