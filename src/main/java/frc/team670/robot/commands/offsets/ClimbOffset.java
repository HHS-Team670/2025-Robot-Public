package frc.team670.robot.commands.offsets;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.constants.ClimbConstants;
import frc.team670.robot.subsystems.Climb;

public class ClimbOffset extends InstantCommand {

  private Climb mClimb = Climb.getInstance();
  private boolean positive;
  private static final double offset = 3;

  public ClimbOffset(boolean positive) {
    addRequirements(mClimb);
    this.positive = positive;
  }

  @Override
  public void initialize() {
    mClimb.addSubsystemOffset(
        MustangMath.getRotationsFromDegrees(
            positive ? offset : -offset, ClimbConstants.GEAR_RATIO));
  }
}
