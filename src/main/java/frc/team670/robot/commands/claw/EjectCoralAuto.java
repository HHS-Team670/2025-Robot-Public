package frc.team670.robot.commands.claw;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.team670.robot.constants.ClawConstants;
import frc.team670.robot.subsystems.Claw;

public class EjectCoralAuto extends Command {
  private Claw claw = Claw.getInstance();
  private Timer timer;

  public EjectCoralAuto() {
    this.claw = Claw.getInstance();
    this.timer = new Timer();
    addRequirements(claw);
  }

  @Override
  public void initialize() {
    timer.start();
    claw.setClawMode(Claw.Status.EJECTING);
  }

  @Override
  public boolean isFinished() {
    return timer.hasElapsed(ClawConstants.kEjectTimeAuto);
  }

  @Override
  public void end(boolean interrupted) {
    timer.stop();
    timer.reset();
  }
}
