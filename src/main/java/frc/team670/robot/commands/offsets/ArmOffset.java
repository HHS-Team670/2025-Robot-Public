package frc.team670.robot.commands.offsets;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.OI;
import frc.team670.robot.constants.ArmConstants;
import frc.team670.robot.constants.RobotPosition;
import frc.team670.robot.subsystems.Arm;

public class ArmOffset extends InstantCommand {

  private Arm mArm = Arm.getInstance();
  private boolean positive;
  private static final double offset = 3;

  public ArmOffset(boolean positive) {
    addRequirements(mArm);
    this.positive = positive;
  }

  @Override
  public void initialize() {
    double signed_offset = positive ? offset : -offset;
    if (OI.calibrationModeOn) {
      RobotPosition.getCurrentRobotPos().addArmOffset(signed_offset);
    } else {
      mArm.addSubsystemOffset(
          MustangMath.getRotationsFromDegrees(signed_offset, ArmConstants.kGearRatio));
    }
  }
}
