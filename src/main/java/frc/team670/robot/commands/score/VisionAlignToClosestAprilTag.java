package frc.team670.robot.commands.score;

import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.VisionCamera;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.OI;
import frc.team670.robot.OI.CORAL_SIDE;
import frc.team670.robot.constants.DrivetrainConstants;
import frc.team670.robot.constants.VisionConstants.VisionSpeeds;
import frc.team670.robot.subsystems.Drivetrain;
import org.dyn4j.geometry.Vector3;

public class VisionAlignToClosestAprilTag extends Command {

  public static VisionAlignToClosestAprilTag currentInstance = null;

  public static boolean AligningToAprilTag = false;

  private final Drivetrain mDrivetrain = Drivetrain.getInstance();

  private double xDist = 0;
  private double yDist = 0;
  private double rotation = 0;

  private boolean hasFoundAprilTag = false;

  private VisionSpeeds speeds;

  // These describe how far away from being perfectly aligned the robot should go
  // to (robot centric)
  private double xOffset;
  private double yOffset;

  private VisionCamera mCamera = null;

  private boolean passedInCoralSide;

  private boolean useTimer;
  private Timer timer;

  public VisionAlignToClosestAprilTag(boolean isLevelL2, boolean useTimer) {
    addRequirements(mDrivetrain);
    this.speeds = new VisionSpeeds(isLevelL2);
    passedInCoralSide = false;
    this.useTimer = useTimer;
    this.timer = new Timer();
  }

  public VisionAlignToClosestAprilTag(boolean isLevelL2, CORAL_SIDE coralSide, boolean useTimer) {
    addRequirements(mDrivetrain);
    this.speeds = new VisionSpeeds(isLevelL2);
    passedInCoralSide = true;
    this.mCamera = coralSide.getCamera();
    this.useTimer = useTimer;
    this.timer = new Timer();
  }

  @Override
  public void initialize() {
    timer.start();

    if (!passedInCoralSide) {
      this.mCamera = OI.coralSide.getCamera();
    }

    xOffset = DrivetrainConstants.robotLengthWithBumpers / 2 - mCamera.cameraOffset.getX();
    yOffset = 0;

    mDrivetrain.robotCentricControl = true;

    currentInstance = this;

    mDrivetrain.setControl(new SwerveRequest.Idle());

    MustangNotifier.log("Vision/CameraName", mCamera.getName());

    AligningToAprilTag = true;
    mCamera.resetCamera();

    hasFoundAprilTag = false;
  }

  @Override
  public void execute() {
    if (mCamera.closestTarget != null) {
      hasFoundAprilTag = true;
      Transform2d distancesToTarget =
          MustangMath.getRobotCentricDistancesFromCameraToApriltag(mCamera.closestTarget);
      xDist = Math.max(distancesToTarget.getX() - xOffset, 0);
      yDist = distancesToTarget.getY() - yOffset;
      rotation = MustangMath.reflectAlongYAxis(distancesToTarget.getRotation()).getRadians();
    } else if (hasFoundAprilTag) {
      try {

        double xChange = mCamera.robotCentricChangeFromLastTarget.getX();
        double yChange = mCamera.robotCentricChangeFromLastTarget.getY();

        xDist = mCamera.lastSeenTargetTranslation.getX() - xChange - xOffset;
        yDist = mCamera.lastSeenTargetTranslation.getY() - yChange - yOffset;

        double lastAprilTagRotation = mCamera.lastSeenTargetTranslation.getRotation().getRadians();
        if (lastAprilTagRotation > 0) {
          lastAprilTagRotation -= Math.PI;
        } else {
          lastAprilTagRotation += Math.PI;
        }
        rotation =
            lastAprilTagRotation
                + (mCamera.robotCentricChangeFromLastTarget.getRotation().getRadians());
      } catch (Exception error) {
      }
    }

    if (Math.abs(rotation) < Units.degreesToRadians(2)) {
      rotation = 0;
    }

    MustangNotifier.log("Vision/XDist", xDist);
    MustangNotifier.log("Vision/YDist", yDist);

    Vector3 xyrotSpeeds = speeds.applySpeeds(xDist, yDist, rotation);

    MustangNotifier.log("Vision/XVal", xyrotSpeeds.x);
    MustangNotifier.log("Vision/YVal", xyrotSpeeds.y);
    MustangNotifier.log("Vision/RotVal", xyrotSpeeds.z);

    mDrivetrain.setDesiredHeadings(xyrotSpeeds);
  }

  @Override
  public boolean isFinished() {
    // Exit switch toggle this in another command
    if (!AligningToAprilTag) {
      return true;
    }

    if (useTimer && timer.hasElapsed(2.25)) {
      return true;
    }

    return (Math.abs(yDist) <= 0.02) && (Math.abs(xDist) < 0.05) && hasFoundAprilTag;
  }

  @Override
  public void end(boolean interrupted) {
    mDrivetrain.setControl(new SwerveRequest.Idle());
    mDrivetrain.robotCentricControl = false;
    AligningToAprilTag = false;
    currentInstance = null;
    timer.stop();
    timer.reset();
  }
}
