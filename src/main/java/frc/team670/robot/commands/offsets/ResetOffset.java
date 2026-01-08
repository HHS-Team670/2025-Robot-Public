package frc.team670.robot.commands.offsets;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.libs.subsystems.KrakenSubsytem;

public class ResetOffset extends InstantCommand {

  private KrakenSubsytem subsytem;

  public ResetOffset(KrakenSubsytem subsytem) {
    addRequirements(subsytem);
    this.subsytem = subsytem;
  }

  @Override
  public void initialize() {
    subsytem.setSubsystemOffset(0);
  }
}
