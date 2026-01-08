package frc.team670.robot.constants;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import org.dyn4j.geometry.Vector3;

public class VisionConstants {
  public static final String[] kVisionCameraIDs = {"ArducamL", "ArducamR"};
  public static final String kLeftVisionCameraID = "ArducamL";
  public static final String kRightVisionCameraID = "ArducamR";
  public static final Transform3d[] kCameraOffsets = {
    // ArducamR - RIGHT
    new Transform3d(
        new Translation3d(
            Units.inchesToMeters(11.42), -Units.inchesToMeters(6.95), Units.inchesToMeters(12.29)),
        new Rotation3d()),
    // ArducamL - LEFT
    new Transform3d(
        new Translation3d(
            Units.inchesToMeters(11.42), Units.inchesToMeters(6.95), Units.inchesToMeters(12.29)),
        new Rotation3d())
  };

  public static class VisionSpeeds {
    public double xSpeedModifier = 1;
    public double ySpeedModifier = 2.65;
    public double rotationSpeedModifier = 5;
    public double xAdjustment = 0.5;
    public double yAdjustment = 0;
    public double rotationAdjustment = 0;

    public VisionSpeeds(boolean isL2) {
      if (isL2) {
        xSpeedModifier = 0.35;
      }
    }

    public Vector3 applySpeeds(double xDist, double yDist, double rot) {
      return new Vector3(
          xDist * xSpeedModifier + xAdjustment,
          yDist * ySpeedModifier + yAdjustment,
          rot * rotationSpeedModifier + rotationAdjustment);
    }
  }
}
