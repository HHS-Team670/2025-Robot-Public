package frc.team670.robot.commands.score;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.team670.robot.OI.CORAL_SIDE;
import frc.team670.robot.commands.MoveToRobotPosition;
import frc.team670.robot.constants.RobotPosition;

public class PrepareShootCoral extends SequentialCommandGroup {
  public PrepareShootCoral(RobotPosition robotPos, boolean useTimer) {
    super(
        new MoveToRobotPosition(robotPos),
        (robotPos == RobotPosition.L1
            ? new InstantCommand()
            : new AlignDelegator(robotPos.equals(RobotPosition.L2), useTimer)));
  }

  public PrepareShootCoral(RobotPosition robotPos, CORAL_SIDE coralSide, boolean useTimer) {
    super(
        new MoveToRobotPosition(robotPos),
        (robotPos == RobotPosition.L1
            ? new InstantCommand()
            : new AlignDelegator(robotPos.equals(RobotPosition.L2), coralSide, useTimer)));
  }
}
