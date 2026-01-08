package frc.team670.robot.commands.OI;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.robot.OI;
import frc.team670.robot.OI.CORAL_SIDE;

public class SetCoralSide extends InstantCommand {
  private CORAL_SIDE coralSide;

  public SetCoralSide(CORAL_SIDE coralSide) {
    this.coralSide = coralSide;
  }

  @Override
  public void initialize() {
    OI.coralSide = this.coralSide;
    MustangNotifier.log("OI/CoralSide", OI.coralSide);
  }
}
