package frc.team670.robot.commands.score;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.OI;
import frc.team670.robot.OI.CORAL_SIDE;
import frc.team670.robot.constants.AprilTagConstants;
import frc.team670.robot.constants.DrivetrainConstants;
import frc.team670.robot.subsystems.Drivetrain;

public class AutoAlignToClosestAprilTag extends Command {
  public static AutoAlignToClosestAprilTag currentInstance = null;
  public static boolean AligningToAprilTag = false;

  private Pose2d finalPose;

  private CORAL_SIDE coralSide;
  private boolean passedInCoralSide;
  private boolean isLevelL2;

  private Pose2d prePose;
  private boolean needsPrePose;
  private boolean hasGoneToPrePose;

  private boolean useTimer;
  private Timer timer = new Timer();

  private final Drivetrain mDrivetrain = Drivetrain.getInstance();

  public AutoAlignToClosestAprilTag(boolean isLevelL2, boolean useTimer) {
    this.isLevelL2 = isLevelL2;
    this.useTimer = useTimer;
    this.passedInCoralSide = false;
    addRequirements(mDrivetrain);
  }

  public AutoAlignToClosestAprilTag(boolean isLevelL2, CORAL_SIDE coralSide, boolean useTimer) {
    this.isLevelL2 = isLevelL2;
    this.useTimer = useTimer;
    this.coralSide = coralSide;
    this.passedInCoralSide = true;
    addRequirements(mDrivetrain);
  }

  @Override
  public void initialize() {
    AligningToAprilTag = true;
    currentInstance = this;
    hasGoneToPrePose = false;

    timer.reset();
    timer.start();

    if (!this.passedInCoralSide) {
      this.coralSide = OI.coralSide;
    }

    int targetId = chooseBestAprilTag(coralSide);
    Pose2d targetPosition = AprilTagConstants.aprilTagPositions.get(targetId - 1);

    Transform2d targetToFinalPose =
        MustangMath.robotCentricToFieldCentricDelta(
            new Transform2d(
                -DrivetrainConstants.robotLengthWithBumpers / 2,
                Units.inchesToMeters(6.5) * (coralSide == CORAL_SIDE.LEFT ? 1 : -1),
                new Rotation2d(Math.PI)),
            targetPosition.getRotation().rotateBy(new Rotation2d(Math.PI)));

    finalPose =
        new Pose2d(
            targetPosition.getX() + targetToFinalPose.getX(),
            targetPosition.getY() + targetToFinalPose.getY(),
            targetPosition.getRotation().rotateBy(targetToFinalPose.getRotation()));

    Pose2d currentPos = mDrivetrain.getState().Pose;
    Pose2d currentInFinalPosePlane = currentPos.relativeTo(finalPose);
    needsPrePose =
        Math.abs(currentInFinalPosePlane.getX()) < Math.abs(currentInFinalPosePlane.getY());

    if (needsPrePose) {
      Transform2d finalPoseToPrePose =
          MustangMath.robotCentricToFieldCentricDelta(
              new Transform2d(
                  -0.5, 0.07 * Math.signum(currentInFinalPosePlane.getY()), new Rotation2d()),
              targetPosition.getRotation().rotateBy(new Rotation2d(Math.PI)));

      prePose =
          new Pose2d(
              finalPose.getX() + finalPoseToPrePose.getX(),
              finalPose.getY() + finalPoseToPrePose.getY(),
              finalPose.getRotation().rotateBy(finalPoseToPrePose.getRotation()));
    } else {
      hasGoneToPrePose = true;
    }

    mDrivetrain.robotCentricControl = false;
  }

  @Override
  public void execute() {
    Pose2d currentTargetPos = (needsPrePose && !hasGoneToPrePose ? prePose : finalPose);

    Pose2d currentPose = mDrivetrain.getState().Pose;

    MustangNotifier.log("Vision/AutoAlignTargetPose", currentTargetPos);
    MustangNotifier.log("Vision/NeedsPrePose", needsPrePose);
    MustangNotifier.log("Vision/HasGoneToPrePose", hasGoneToPrePose);

    // TODO: Move in the direction of a bisector of a current velocity and direction
    // to target, avoid sudden change in momentum

    Translation2d directionToTarget =
        currentTargetPos.getTranslation().minus(currentPose.getTranslation());
    double norm = directionToTarget.getNorm();

    // guard against 0 division
    Translation2d normalizedDirection;
    if (norm < 1e-6) {
      normalizedDirection = new Translation2d(0, 0);
    } else {
      normalizedDirection = directionToTarget.div(norm);
    }

    double speed =
        DrivetrainConstants.MaxSpeed
            * Math.tanh(
                (isLevelL2 ? 0.1 : 0.85) * MustangMath.distance(currentPose, currentTargetPos));

    double vx = normalizedDirection.getX() * speed;
    double vy = normalizedDirection.getY() * speed;

    double currentAngle = currentPose.getRotation().getRadians();
    double targetAngle = currentTargetPos.getRotation().getRadians();
    double angleError = targetAngle - currentAngle;

    // Normalize to [-180, 180]
    angleError = ((angleError + Math.PI) % (Math.PI * 2)) - Math.PI;

    // increase the cofficient of angleError to make it slow down later
    double rotationalVelocity = DrivetrainConstants.MaxAngularRate * Math.tanh(2 * angleError);

    mDrivetrain.setDesiredHeadings(-vx, -vy, rotationalVelocity);

    if (needsPrePose && !hasGoneToPrePose) {
      if (MustangMath.distance(currentPose, prePose) < 0.03) {
        hasGoneToPrePose = true;
      }
    }
  }

  @Override
  public boolean isFinished() {
    // Exit switch toggle this in another command
    if (!AligningToAprilTag) {
      return true;
    }

    if (useTimer && timer.hasElapsed(3)) {
      return true;
    }

    return MustangMath.distance(mDrivetrain.getState().Pose, finalPose) < 0.03 && hasGoneToPrePose;
  }

  @Override
  public void end(boolean interrupted) {
    timer.stop();
    AligningToAprilTag = false;
    currentInstance = null;
  }

  private int chooseBestAprilTag(CORAL_SIDE coralSide) {
    double minScore = Double.MAX_VALUE;
    int bestAprilTag = -1;

    double robotAngle = mDrivetrain.getState().Pose.getRotation().getRadians();
    // Normalize angle
    robotAngle = ((robotAngle % (2 * Math.PI)) + (2 * Math.PI)) % (2 * Math.PI);

    int allianceArrayOffset = (OI.alliance == Alliance.Red) ? 0 : 12;
    int sideArrayOffset = (coralSide == CORAL_SIDE.LEFT) ? 0 : 1;

    for (int i = 0; i < 6; i++) {
      int index = allianceArrayOffset + (i * 2) + sideArrayOffset;
      Pose2d coralLocation = AprilTagConstants.coralAlignmentPositions.get(index);

      double dist = MustangMath.distance(mDrivetrain.getState().Pose, coralLocation);
      double targetAngle = coralLocation.getRotation().getRadians();
      double angleDiff = Math.abs(targetAngle - robotAngle);
      angleDiff = Math.min(angleDiff, 2 * Math.PI - angleDiff);

      double score =
          AprilTagConstants.angleWeight * angleDiff + AprilTagConstants.distanceWeight * dist;

      if (score < minScore) {
        minScore = score;
        bestAprilTag = i;
      }
    }

    // return april tag id
    return bestAprilTag + ((OI.alliance == Alliance.Red) ? 6 : 17);
  }
}
