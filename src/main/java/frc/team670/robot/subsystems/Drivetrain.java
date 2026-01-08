package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.DrivetrainConstants.BackLeft;
import static frc.team670.robot.constants.DrivetrainConstants.BackRight;
import static frc.team670.robot.constants.DrivetrainConstants.DrivetrainConstants;
import static frc.team670.robot.constants.DrivetrainConstants.FrontLeft;
import static frc.team670.robot.constants.DrivetrainConstants.FrontRight;
import static frc.team670.robot.constants.DrivetrainConstants.MaxAngularRate;
import static frc.team670.robot.constants.DrivetrainConstants.MaxSpeed;
import static frc.team670.robot.constants.DrivetrainConstants.fieldCentricDrive;
import static frc.team670.robot.constants.DrivetrainConstants.maxEstimationDeviation;
import static frc.team670.robot.constants.DrivetrainConstants.minEstimationDeviation;
import static frc.team670.robot.constants.DrivetrainConstants.robotCentricDrive;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotSpeeds;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.auton.ChoreoCommand;
import frc.team670.libs.health.Health;
import frc.team670.libs.health.HealthChecker;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.oi.XboxJoysticButtons;
import frc.team670.libs.subsystems.DebugSubsytem;
import frc.team670.libs.subsystems.HealthySubsytem;
import frc.team670.libs.subsystems.VisionCamera;
import frc.team670.libs.utils.MustangMath;
import frc.team670.libs.utils.TalonFXUtils;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import org.dyn4j.geometry.Vector3;
import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.Logger;

public class Drivetrain extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder>
    implements Subsystem, HealthySubsytem, DebugSubsytem {

  private SwerveDrivePoseEstimator poseEstimator;

  private double xVel = 0;
  private double yVel = 0;
  private double rot = 0;
  private boolean useHeadings = false;
  public boolean robotCentricControl = true;

  public static final Drivetrain mInstance = new Drivetrain();

  public static Drivetrain getInstance() {
    return mInstance;
  }

  private final ApplyRobotSpeeds choreoControl = new ApplyRobotSpeeds();

  private Drivetrain() {
    super(
        TalonFX::new,
        TalonFX::new,
        CANcoder::new,
        DrivetrainConstants,
        FrontLeft,
        FrontRight,
        BackLeft,
        BackRight);
    Matrix<N3, N1> stateDevs = VecBuilder.fill(0.1, 0.1, 0.1);
    Matrix<N3, N1> visionDevs = VecBuilder.fill(0.2, 0.2, 0.2);
    poseEstimator =
        new SwerveDrivePoseEstimator(
            getKinematics(),
            getState().RawHeading,
            getState().ModulePositions,
            getState().Pose,
            stateDevs,
            visionDevs);
  }

  private boolean isConfigured = false;

  public void configureAutoBuilder() throws IOException, ParseException {
    if (isConfigured) {
      return;
    }
    final var conf = RobotConfig.fromGUISettings();
    AutoBuilder.configure(
        () -> getState().Pose,
        this::resetPose,
        () -> getState().Speeds,
        (speeds, ff) ->
            setControl(
                choreoControl
                    .withSpeeds(speeds)
                    .withWheelForceFeedforwardsX(ff.robotRelativeForcesXNewtons())
                    .withWheelForceFeedforwardsY(ff.robotRelativeForcesYNewtons())),
        new PPHolonomicDriveController(new PIDConstants(10, 0, 0), new PIDConstants(7, 0, 0)),
        conf,
        () -> false,
        mInstance);
    isConfigured = true;
  }

  public List<TalonFX> getMotors() {
    final List<TalonFX> motors = new ArrayList<>();
    for (final SwerveModule<TalonFX, TalonFX, CANcoder> m : getModules()) {
      motors.add(m.getDriveMotor());
      motors.add(m.getSteerMotor());
    }
    return motors;
  }

  public void setDesiredHeadings(double x, double y, double rot) {
    this.useHeadings = true;
    this.xVel = x;
    this.yVel = y;
    this.rot = rot;
  }

  public void setDesiredHeadings(Vector3 xyrotSpeeds) {
    this.useHeadings = true;
    this.xVel = xyrotSpeeds.x;
    this.yVel = xyrotSpeeds.y;
    this.rot = xyrotSpeeds.z;
  }

  @Override
  public void resetPose(Pose2d pose) {
    super.resetPose(pose);
    poseEstimator.resetPose(pose);
  }

  @Override
  public void periodic() {
    if (!ChoreoCommand.isRunning) {
      if (!useHeadings) {
        xVel = -XboxJoysticButtons.driverUtils.getLeftStickY() * MaxSpeed;
        yVel = -XboxJoysticButtons.driverUtils.getLeftStickX() * MaxSpeed;
        rot = -XboxJoysticButtons.driverUtils.getRightStickX() * MaxAngularRate;
      }

      if (robotCentricControl && useHeadings) {
        setControl(
            robotCentricDrive.withVelocityX(xVel).withVelocityY(yVel).withRotationalRate(rot));
      } else {
        setControl(
            fieldCentricDrive.withVelocityX(xVel).withVelocityY(yVel).withRotationalRate(rot));
      }

      useHeadings = false;
    }
    Vision.getInstance().visionCameraPeriodic();
    poseEstimator.update(getState().RawHeading, getState().ModulePositions);
    for (VisionCamera camera : VisionCamera.allCameras) {
      for (Pose2d estimatedPos : camera.estimatedRobotPoses) {
        poseEstimator.addVisionMeasurement(estimatedPos, camera.seenTargetsTimestamp);

        MustangNotifier.log(
            "Drivetrain/EstimatedPos"
                + camera.getName()
                + camera.estimatedRobotPoses.indexOf(estimatedPos),
            estimatedPos);
      }
    }

    Pose2d finalEstimatedPose =
        new Pose2d(
            poseEstimator.getEstimatedPosition().getX(),
            poseEstimator.getEstimatedPosition().getY(),
            getState().Pose.getRotation());

    double deviation = MustangMath.distance(finalEstimatedPose, getState().Pose);

    // margin to prevent constantly reset pose
    if (MustangMath.between(deviation, minEstimationDeviation, maxEstimationDeviation)) {
      Logger.recordOutput("Vision/HasResetPose", finalEstimatedPose);
      super.resetPose(finalEstimatedPose);
    }

    MustangNotifier.setContext(this);
    HealthChecker.reportHealth(this, checkHealth());
    debugSubsystem();
    MustangNotifier.clearContext();
  }

  public void debugSubsystem() {
    MustangNotifier.log("CurrentPose2d", this.getState().Pose);

    for (int i = 0; i < this.getModules().length; i++) {
      SwerveModule<TalonFX, TalonFX, CANcoder> sm = getModules()[i];
      MustangNotifier.log("Module" + i + "/EncoderPosition", sm.getEncoder().getPosition());
      MustangNotifier.log("Module" + i + "/EncoderVelocity", sm.getEncoder().getVelocity());
      MustangNotifier.log(
          "Module" + i + "/EncoderSupplyVoltage", sm.getEncoder().getSupplyVoltage());
      MustangNotifier.log("Module" + i + "/Network", sm.getEncoder().getNetwork());
      MustangNotifier.log("Module" + i + "AbsolutePosition", sm.getEncoder().getAbsolutePosition());
    }
  }

  @Override
  public Health checkHealth() {
    final List<TalonFX> motors = getMotors();
    Health healthState = Health.UNKNOWN;

    for (final TalonFX m : motors) {
      if (!TalonFXUtils.isHealthy(m)) {
        healthState = Health.YELLOW; // Never set drivetrain health to red
      }
    }
    if (healthState == Health.UNKNOWN) {
      healthState = Health.GREEN;
    }
    return healthState;
  }
}
