package frc.team670.libs.auton;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.team670.libs.commands.CopyCommand;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.robot.subsystems.Drivetrain;

public class ChoreoCommand extends CopyCommand {

  private final Drivetrain drivetrain = Drivetrain.getInstance();
  private Pose2d initialPose2d;
  private Alliance alliance;
  private boolean isFirst;
  public static boolean isRunning = false;

  public ChoreoCommand(String choreoPath, boolean mirrorPath, Alliance alliance, boolean isFirst) {
    this.alliance = alliance;
    this.isFirst = isFirst;

    try {
      drivetrain.configureAutoBuilder();
      PathPlannerPath path = PathPlannerPath.fromChoreoTrajectory(choreoPath);
      if (path == null) {
        throw new RuntimeException("Path is Null");
      }

      if (mirrorPath) {
        path = path.mirrorPath();
      }

      if (alliance == Alliance.Red) {
        path = path.flipPath();
      }

      final RobotConfig config = RobotConfig.fromGUISettings();
      final PathPlannerTrajectory traj =
          path.generateTrajectory(
              drivetrain.getState().Speeds, drivetrain.getState().RawHeading, config);
      initialPose2d = traj.getInitialPose();
      Command auto = AutoBuilder.followPath(path);
      setCommand(auto);
      addRequirements(drivetrain);
    } catch (Exception e) {
      MustangNotifier.error(e);
    }
    MustangNotifier.log("Auto/AutoConstructed", true);
  }

  @Override
  public void initialize() {
    MustangNotifier.log("Auto/AutoInit", true);
    MustangNotifier.log("Auto/InitialPose", initialPose2d);
    drivetrain.resetPose(initialPose2d);
    if (isFirst) {
      drivetrain.setOperatorPerspectiveForward(
          new Rotation2d(Math.PI - initialPose2d.getRotation().getRadians()));
    }
    super.initialize();
    isRunning = true;
  }

  @Override
  public void end(boolean interrupted) {
    isRunning = false;
    super.end(interrupted);
  }
}
