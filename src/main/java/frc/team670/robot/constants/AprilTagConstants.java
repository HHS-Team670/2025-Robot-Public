package frc.team670.robot.constants;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.util.Units;
import frc.team670.libs.utils.MustangMath;
import java.util.ArrayList;
import java.util.List;

public class AprilTagConstants {
  public static final double angleWeight = -0.1031;
  public static final double distanceWeight = 1.97685;

  public static final int[] redReefTags = new int[] {6, 7, 8, 9, 10, 11};
  public static final int[] redStationTags = new int[] {1, 2};
  public static final int[] redProcessorTags = new int[] {3};

  public static final int[] blueReefTags = new int[] {17, 18, 19, 20, 21, 22};
  public static final int[] blueStationTags = new int[] {12, 13};
  public static final int[] blueProcessorTags = new int[] {16};

  public static final int[] allAprilTags =
      new int[] {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22};

  // https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025FieldDrawings-FieldLayoutAndMarking.pdf
  // (pg 4)
  public static final List<Pose2d> aprilTagPositions =
      new ArrayList<>(
          List.of(
              new Pose2d(657.37, 25.80, new Rotation2d(Units.degreesToRadians(126))),
              new Pose2d(657.37, 291.20, new Rotation2d(Units.degreesToRadians(234))),
              new Pose2d(455.15, 317.15, new Rotation2d(Units.degreesToRadians(270))),
              new Pose2d(365.20, 241.64, new Rotation2d(Units.degreesToRadians(0))),
              new Pose2d(365.20, 75.39, new Rotation2d(Units.degreesToRadians(0))),
              new Pose2d(530.49, 130.17, new Rotation2d(Units.degreesToRadians(300))),
              new Pose2d(546.87, 158.50, new Rotation2d(Units.degreesToRadians(0))),
              new Pose2d(530.49, 186.83, new Rotation2d(Units.degreesToRadians(60))),
              new Pose2d(497.77, 186.83, new Rotation2d(Units.degreesToRadians(120))),
              new Pose2d(481.39, 158.50, new Rotation2d(Units.degreesToRadians(180))),
              new Pose2d(497.77, 130.17, new Rotation2d(Units.degreesToRadians(240))),
              new Pose2d(33.51, 25.80, new Rotation2d(Units.degreesToRadians(54))),
              new Pose2d(33.51, 291.20, new Rotation2d(Units.degreesToRadians(306))),
              new Pose2d(325.68, 241.64, new Rotation2d(Units.degreesToRadians(180))),
              new Pose2d(325.68, 75.39, new Rotation2d(Units.degreesToRadians(180))),
              new Pose2d(235.73, -0.15, new Rotation2d(Units.degreesToRadians(90))),
              new Pose2d(160.39, 130.17, new Rotation2d(Units.degreesToRadians(240))),
              new Pose2d(144.00, 158.50, new Rotation2d(Units.degreesToRadians(180))),
              new Pose2d(160.39, 186.83, new Rotation2d(Units.degreesToRadians(120))),
              new Pose2d(193.10, 186.83, new Rotation2d(Units.degreesToRadians(60))),
              new Pose2d(209.49, 158.50, new Rotation2d(Units.degreesToRadians(0))),
              new Pose2d(193.10, 130.17, new Rotation2d(Units.degreesToRadians(300)))));

  static {
    // Convert inches to meters
    for (int i = 0; i < aprilTagPositions.size(); i++) {
      Pose2d aprilTagPos = aprilTagPositions.get(i);
      aprilTagPositions.set(
          i,
          new Pose2d(
              Units.inchesToMeters(aprilTagPos.getX()),
              Units.inchesToMeters(aprilTagPos.getY()),
              aprilTagPos.getRotation()));
    }
  }

  public static final List<Pose2d> coralAlignmentPositions = new ArrayList<>();

  // Calculate alignment positions dynamically from april tags
  static {
    // red alliance
    for (int i = 0; i < 6; i++) {
      Pose2d tagPose = aprilTagPositions.get(redReefTags[i] - 1);
      addAlignmentPositions(tagPose);
    }

    // blue alliance
    for (int i = 0; i < 6; i++) {
      Pose2d tagPose = aprilTagPositions.get(blueReefTags[i] - 1);
      addAlignmentPositions(tagPose);
    }
  }

  private static void addAlignmentPositions(Pose2d tagPose) {
    // Calculate left alignment position
    Transform2d targetToLeftPose =
        MustangMath.robotCentricToFieldCentricDelta(
            new Transform2d(
                -DrivetrainConstants.robotLengthWithBumpers / 2,
                Units.inchesToMeters(6.5) * 1, // Left side
                new Rotation2d(Math.PI)),
            tagPose.getRotation().rotateBy(new Rotation2d(Math.PI)));

    Pose2d leftAlignment =
        new Pose2d(
            tagPose.getX() + targetToLeftPose.getX(),
            tagPose.getY() + targetToLeftPose.getY(),
            tagPose.getRotation().rotateBy(targetToLeftPose.getRotation()));

    // Calculate right alignment position
    Transform2d targetToRightPose =
        MustangMath.robotCentricToFieldCentricDelta(
            new Transform2d(
                -DrivetrainConstants.robotLengthWithBumpers / 2,
                Units.inchesToMeters(6.5) * -1, // Right side
                new Rotation2d(Math.PI)),
            tagPose.getRotation().rotateBy(new Rotation2d(Math.PI)));

    Pose2d rightAlignment =
        new Pose2d(
            tagPose.getX() + targetToRightPose.getX(),
            tagPose.getY() + targetToRightPose.getY(),
            tagPose.getRotation().rotateBy(targetToRightPose.getRotation()));

    coralAlignmentPositions.add(leftAlignment);
    coralAlignmentPositions.add(rightAlignment);
  }
}
