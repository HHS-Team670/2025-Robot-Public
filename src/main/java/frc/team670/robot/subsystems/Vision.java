package frc.team670.robot.subsystems;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.health.Health;
import frc.team670.libs.health.HealthChecker;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.DebugSubsytem;
import frc.team670.libs.subsystems.HealthySubsytem;
import frc.team670.libs.subsystems.VisionCamera;
import frc.team670.robot.OI;
import frc.team670.robot.commands.score.AutoAlignToClosestAprilTag;
import frc.team670.robot.commands.score.VisionAlignToClosestAprilTag;
import frc.team670.robot.constants.AprilTagConstants;
import frc.team670.robot.constants.VisionConstants;
import java.util.ArrayList;
import java.util.List;

public class Vision implements Subsystem, HealthySubsytem, DebugSubsytem {

  public int[] allowedAprilTags = null;

  public final VisionCamera leftCamera =
      new VisionCamera(
          VisionConstants.kLeftVisionCameraID,
          VisionConstants.kCameraOffsets[1],
          this::findAllowedTargets);
  public final VisionCamera rightCamera =
      new VisionCamera(
          VisionConstants.kRightVisionCameraID,
          VisionConstants.kCameraOffsets[0],
          this::findAllowedTargets);

  private static Vision mInstance = null;

  public static synchronized Vision getInstance() {
    mInstance = mInstance == null ? new Vision() : mInstance;
    return mInstance;
  }

  public void visionCameraPeriodic() {
    for (VisionCamera camera : VisionCamera.allCameras) {
      camera.cameraPeriodic(Drivetrain.getInstance().getState());
    }
  }

  private Vision() {}

  private List<Integer> findAllowedTargets() {
    List<Integer> allowedTargets = new ArrayList<Integer>();

    if (OI.alliance != null) {
      int[] tags =
          OI.alliance == DriverStation.Alliance.Red
              ? AprilTagConstants.redReefTags
              : AprilTagConstants.blueReefTags;

      for (int tag : tags) {
        allowedTargets.add(tag);
      }
    }

    return allowedTargets;
  }

  @Override
  public void debugSubsystem() {
    MustangNotifier.log(
        "VisionAligningToAprilTag", VisionAlignToClosestAprilTag.AligningToAprilTag);
    MustangNotifier.log("AutoAligningToAprilTag", AutoAlignToClosestAprilTag.AligningToAprilTag);

    MustangNotifier.log(
        "AllowedAprilTags", allowedAprilTags == null ? new int[] {} : allowedAprilTags);
  }

  @Override
  public void periodic() {
    HealthChecker.reportHealth(this, checkHealth());

    MustangNotifier.setContext(this);

    debugSubsystem();
    MustangNotifier.clearContext();
  }

  @Override
  public Health checkHealth() {
    Health state = Health.GREEN;
    int counter = 0;
    // checks through the photon cameras and checks if they are null or !connected
    for (VisionCamera camera : VisionCamera.allCameras) {
      if (camera == null || !camera.isConnected()) {
        state = Health.YELLOW;
        counter++;
      }
    }
    // iff all of the cameras are null or not connected
    if (counter == VisionCamera.allCameras.size() && VisionCamera.allCameras.size() != 0) {
      state = Health.YELLOW;
    }
    return state;
  }
}
