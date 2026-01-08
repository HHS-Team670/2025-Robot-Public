package frc.team670.robot.commands;

import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.robot.subsystems.Arm;
import frc.team670.robot.subsystems.Climb;
import frc.team670.robot.subsystems.Elevator;
import frc.team670.robot.subsystems.Tilter;

public class Idle extends InstantCommand {

  private final Arm mArm = Arm.getInstance();
  private final Tilter mTilter = Tilter.getInstance();
  private final Elevator mElevator = Elevator.getInstance();
  private final Climb mClimb = Climb.getInstance();
  private int counter = 0;

  public Idle() {}

  @Override
  public void initialize() {
    if (counter % 2 == 0) {
      mArm.getMotor(0).setNeutralMode(NeutralModeValue.Coast);
      mTilter.getMotor(0).setNeutralMode(NeutralModeValue.Coast);
      mElevator.getMotor(0).setNeutralMode(NeutralModeValue.Coast);
      mElevator.getMotor(1).setNeutralMode(NeutralModeValue.Coast);
      mClimb.getMotor(0).setNeutralMode(NeutralModeValue.Coast);
      counter++;
    } else {
      mArm.getMotor(0).setNeutralMode(NeutralModeValue.Brake);
      mTilter.getMotor(0).setNeutralMode(NeutralModeValue.Brake);
      mElevator.getMotor(0).setNeutralMode(NeutralModeValue.Brake);
      mElevator.getMotor(1).setNeutralMode(NeutralModeValue.Brake);
      mClimb.getMotor(0).setNeutralMode(NeutralModeValue.Brake);
      counter++;
    }
  }
}
