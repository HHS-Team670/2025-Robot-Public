package frc.team670.robot.commands.claw;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.team670.robot.subsystems.Claw;
import frc.team670.robot.subsystems.Claw.Status;

public class IntakeCoralAuto extends Command {
  private Claw claw;
  private Timer timer;

  public IntakeCoralAuto() {
    this.claw = Claw.getInstance();
    this.timer = new Timer();
    addRequirements(claw);
  }

  @Override
  public void initialize() {
    claw.setClawMode(Status.INTAKING);
    timer.start();
  }

  @Override
  public boolean isFinished() {
    return claw.hasCoral() || timer.hasElapsed(4);
  }

  @Override
  public void end(boolean interrupted) {
    timer.stop();
    timer.reset();
  }
}
