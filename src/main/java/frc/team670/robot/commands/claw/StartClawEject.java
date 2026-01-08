package frc.team670.robot.commands.claw;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.robot.commands.score.AutoAlignToClosestAprilTag;
import frc.team670.robot.commands.score.VisionAlignToClosestAprilTag;
import frc.team670.robot.subsystems.Claw;

public class StartClawEject extends InstantCommand {
  private final Claw mClaw = Claw.getInstance();

  public StartClawEject() {
    addRequirements(mClaw);
  }

  @Override
  public void initialize() {
    if (VisionAlignToClosestAprilTag.AligningToAprilTag) {
      VisionAlignToClosestAprilTag.currentInstance.cancel();
      VisionAlignToClosestAprilTag.AligningToAprilTag = false;
    } else if (AutoAlignToClosestAprilTag.AligningToAprilTag) {
      AutoAlignToClosestAprilTag.currentInstance.cancel();
      AutoAlignToClosestAprilTag.AligningToAprilTag = false;
    } else {
      mClaw.setClawMode(Claw.Status.EJECTING);
    }
  }
}
