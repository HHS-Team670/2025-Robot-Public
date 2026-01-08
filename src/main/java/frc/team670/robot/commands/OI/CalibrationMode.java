package frc.team670.robot.commands.OI;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.robot.OI;

public class CalibrationMode extends InstantCommand {
  private boolean calibrationModeOn;

  public CalibrationMode(boolean calibrationModeOn) {
    this.calibrationModeOn = calibrationModeOn;
  }

  @Override
  public void initialize() {
    OI.calibrationModeOn = calibrationModeOn;
    MustangNotifier.log("OI/CalibrationModeOn", OI.calibrationModeOn);
  }
}
