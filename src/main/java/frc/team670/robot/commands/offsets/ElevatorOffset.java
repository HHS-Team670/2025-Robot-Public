package frc.team670.robot.commands.offsets;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.robot.OI;
import frc.team670.robot.constants.RobotPosition;
import frc.team670.robot.subsystems.Elevator;

public class ElevatorOffset extends InstantCommand {

  private Elevator mElevator = Elevator.getInstance();
  private boolean positive;
  private static final double offset = 0.03;

  public ElevatorOffset(boolean positive) {
    addRequirements(mElevator);
    this.positive = positive;
  }

  @Override
  public void initialize() {
    double signed_offset = positive ? offset : -offset;
    if (OI.calibrationModeOn) {
      RobotPosition.getCurrentRobotPos().addElevatorOffset(signed_offset);
    } else {
      mElevator.addOffsetMeters(signed_offset);
    }
  }
}
