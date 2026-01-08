package frc.team670.robot.commands.OI;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.robot.OI;
import frc.team670.robot.subsystems.AlgaeManipulator;
import frc.team670.robot.subsystems.AlgaeManipulator.Mode;
import frc.team670.robot.subsystems.Claw;
import frc.team670.robot.subsystems.Claw.Status;

public class SetCoralMode extends InstantCommand {
  private boolean coralModeOn;
  private AlgaeManipulator mAlgaeManipulator;
  private Claw mClaw;

  public SetCoralMode(boolean coralModeOn) {
    this.mAlgaeManipulator = AlgaeManipulator.getInstance();
    this.mClaw = Claw.getInstance();
    this.coralModeOn = coralModeOn;
  }

  @Override
  public void initialize() {
    OI.coralModeOn = coralModeOn;
    if (coralModeOn) {
      mAlgaeManipulator.setAlgaeManipulatorMode(Mode.OFF);
    } else {
      mClaw.setClawMode(Status.OFF);
    }
    MustangNotifier.log("OI/CoralModeOn", OI.coralModeOn);
  }
}
