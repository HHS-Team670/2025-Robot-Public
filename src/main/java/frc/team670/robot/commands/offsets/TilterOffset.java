package frc.team670.robot.commands.offsets;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.OI;
import frc.team670.robot.constants.RobotPosition;
import frc.team670.robot.constants.TilterConstants;
import frc.team670.robot.subsystems.Tilter;

public class TilterOffset extends InstantCommand {

  private Tilter mTilter = Tilter.getInstance();
  private boolean positive;
  private static final double offset = 3;

  public TilterOffset(boolean positive) {
    addRequirements(mTilter);
    this.positive = positive;
  }

  @Override
  public void initialize() {
    double signed_offset = positive ? offset : -offset;
    if (OI.calibrationModeOn) {
      RobotPosition.getCurrentRobotPos().addTilterOffset(signed_offset);
    } else {
      mTilter.addSubsystemOffset(
          MustangMath.getRotationsFromDegrees(signed_offset, TilterConstants.kGearRatio));
    }
  }
}
