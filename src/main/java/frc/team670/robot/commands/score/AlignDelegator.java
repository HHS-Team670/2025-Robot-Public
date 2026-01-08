package frc.team670.robot.commands.score;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.robot.OI.CORAL_SIDE;
import frc.team670.robot.subsystems.Drivetrain;

public class AlignDelegator extends InstantCommand {

  private boolean isLevelL2;
  private boolean useTimer;
  private CORAL_SIDE side;

  private static boolean autoStarted = false;

  private final Drivetrain mDrivetrain = Drivetrain.getInstance();

  public AlignDelegator(boolean isLevelL2, boolean useTimer) {
    this.isLevelL2 = isLevelL2;
    this.useTimer = useTimer;
    addRequirements(mDrivetrain);
  }

  public AlignDelegator(boolean isLevelL2, CORAL_SIDE coralSide, boolean useTimer) {
    this.isLevelL2 = isLevelL2;
    this.useTimer = useTimer;
    addRequirements(mDrivetrain);
  }

  @Override
  public void initialize() {
    if (autoStarted) {
      if (side == null) {
        new AutoAlignToClosestAprilTag(isLevelL2, useTimer).schedule();
      } else {
        new AutoAlignToClosestAprilTag(isLevelL2, side, useTimer).schedule();
      }
    } else {
      if (side == null) {
        new VisionAlignToClosestAprilTag(isLevelL2, useTimer).schedule();
      } else {
        new VisionAlignToClosestAprilTag(isLevelL2, side, useTimer).schedule();
      }
    }
  }

  public static void setAutoStarted(boolean autoStarted) {
    AlignDelegator.autoStarted = autoStarted;
  }
}
