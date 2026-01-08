package frc.team670.robot.commands.climb;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.robot.commands.MoveToRobotPosition;
import frc.team670.robot.constants.RobotPosition;
import frc.team670.robot.subsystems.Climb;
import frc.team670.robot.subsystems.Climb.ClimbState;

public class SetClimbState extends InstantCommand {
  private final Climb mClimb = Climb.getInstance();
  private final ClimbState climbState;

  public SetClimbState(ClimbState climbState) {
    addRequirements(mClimb);
    this.climbState = climbState;
  }

  @Override
  public void initialize() {
    mClimb.setClimbMode(climbState);
    if (climbState == ClimbState.CLIMB) {
      new MoveToRobotPosition(RobotPosition.CLIMB).schedule();
    }
  }
}
