package frc.team670.robot;

import static frc.team670.libs.oi.XboxJoysticButtons.Driver_ButtonA;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_ButtonB;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_ButtonBack;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_ButtonStart;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_ButtonX;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_ButtonY;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_Dpad_East;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_Dpad_North;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_Dpad_NorthEast;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_Dpad_NorthWest;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_Dpad_South;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_Dpad_SouthEast;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_Dpad_SouthWest;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_Dpad_West;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_LeftBumper;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_LeftTrigger;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_RightBumper;
import static frc.team670.libs.oi.XboxJoysticButtons.Driver_RightTrigger;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_ButtonA;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_ButtonB;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_ButtonBack;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_ButtonStart;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_ButtonX;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_ButtonY;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_Dpad_East;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_Dpad_North;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_Dpad_South;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_Dpad_West;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_LeftBumper;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_LeftTrigger;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_RightBumper;
import static frc.team670.libs.oi.XboxJoysticButtons.Operator_RightTrigger;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.XboxController;
import frc.team670.libs.commands.ButtonCommand;
import frc.team670.libs.oi.XboxJoysticButtons;
import frc.team670.libs.subsystems.VisionCamera;
import frc.team670.robot.commands.AlgaeManipulator.AlgaeManipulatorIntake;
import frc.team670.robot.commands.AlgaeManipulator.ManipulateAlgae;
import frc.team670.robot.commands.AlgaeManipulator.ScoreBarge;
import frc.team670.robot.commands.Idle;
import frc.team670.robot.commands.MoveToRobotPosition;
import frc.team670.robot.commands.OI.CalibrationMode;
import frc.team670.robot.commands.OI.SetCoralMode;
import frc.team670.robot.commands.OI.SetCoralSide;
import frc.team670.robot.commands.claw.CoralIntake;
import frc.team670.robot.commands.claw.StartClawEject;
import frc.team670.robot.commands.climb.SetClimbState;
import frc.team670.robot.commands.offsets.ArmOffset;
import frc.team670.robot.commands.offsets.ClimbOffset;
import frc.team670.robot.commands.offsets.ElevatorOffset;
import frc.team670.robot.commands.offsets.ResetOffset;
import frc.team670.robot.commands.offsets.TilterOffset;
import frc.team670.robot.commands.score.PrepareShootCoral;
import frc.team670.robot.constants.RobotPosition;
import frc.team670.robot.subsystems.Arm;
import frc.team670.robot.subsystems.Climb.ClimbState;
import frc.team670.robot.subsystems.Drivetrain;
import frc.team670.robot.subsystems.Elevator;
import frc.team670.robot.subsystems.Tilter;
import frc.team670.robot.subsystems.Vision;
import java.util.Optional;

public class OI {
  public enum CORAL_SIDE {
    LEFT(Vision.getInstance().rightCamera),
    RIGHT(Vision.getInstance().leftCamera);

    private final VisionCamera cam;

    private CORAL_SIDE(VisionCamera cam) {
      this.cam = cam;
    }

    public VisionCamera getCamera() {
      return cam;
    }
  }

  public static final XboxController driver = XboxJoysticButtons.getDriverController();
  public static final XboxController operator = XboxJoysticButtons.getOperatorController();

  public static Optional<Alliance> allianceOptional = DriverStation.getAlliance();
  public static Alliance alliance = allianceOptional.isPresent() ? allianceOptional.get() : null;
  public static CORAL_SIDE coralSide = CORAL_SIDE.RIGHT;
  public static boolean coralModeOn = true;
  public static boolean calibrationModeOn = true;

  private static Drivetrain mDrivetrain = Drivetrain.getInstance();

  public static Boolean isCoralModeOn() {
    return coralModeOn;
  }

  public static void configureDriverControls() {
    Driver_RightBumper.onTrue(
        new ButtonCommand(new CoralIntake(), new AlgaeManipulatorIntake(true), OI::isCoralModeOn));
    Driver_LeftBumper.onTrue(
        new ButtonCommand(
            new StartClawEject(),
            new ButtonCommand(
                new ScoreBarge(),
                new AlgaeManipulatorIntake(false),
                () -> RobotPosition.isCurrently(RobotPosition.BARGE)),
            OI::isCoralModeOn));
    Driver_ButtonA.onTrue(
        new ButtonCommand(
            new PrepareShootCoral(RobotPosition.L1, false),
            new ManipulateAlgae(false, RobotPosition.PROCESSOR),
            OI::isCoralModeOn));
    Driver_ButtonX.onTrue(
        new ButtonCommand(
            new PrepareShootCoral(RobotPosition.L2, false),
            new ManipulateAlgae(true, RobotPosition.ALGAE23),
            OI::isCoralModeOn));
    Driver_ButtonB.onTrue(
        new ButtonCommand(
            new PrepareShootCoral(RobotPosition.L3, false),
            new ManipulateAlgae(true, RobotPosition.ALGAE34),
            OI::isCoralModeOn));
    Driver_ButtonY.onTrue(
        new ButtonCommand(
            new PrepareShootCoral(RobotPosition.L4, false),
            new MoveToRobotPosition(RobotPosition.BARGE),
            OI::isCoralModeOn));

    Driver_LeftTrigger.onTrue(new SetCoralSide(CORAL_SIDE.LEFT));
    Driver_RightTrigger.onTrue(new SetCoralSide(CORAL_SIDE.RIGHT));

    Driver_Dpad_North.onTrue(new SetClimbState(ClimbState.CLIMB));
    Driver_Dpad_South.onTrue(new SetClimbState(ClimbState.STOW));
    Driver_Dpad_NorthWest.onTrue(new SetCoralMode(false));
    Driver_Dpad_West.onTrue(new SetCoralMode(false));
    Driver_Dpad_SouthWest.onTrue(new SetCoralMode(false));
    Driver_Dpad_NorthEast.onTrue(new SetCoralMode(true));
    Driver_Dpad_East.onTrue(new SetCoralMode(true));
    Driver_Dpad_SouthEast.onTrue(new SetCoralMode(true));

    Driver_ButtonBack.onTrue(new SetClimbState(ClimbState.REST));
    Driver_ButtonStart.onTrue(() -> mDrivetrain.seedFieldCentric());
  }

  public static void configureOperatorControls() {
    Operator_ButtonY.onTrue(new TilterOffset(true));
    Operator_ButtonA.onTrue(new TilterOffset(false));
    Operator_ButtonX.onTrue(new ArmOffset(true));
    Operator_ButtonB.onTrue(new ArmOffset(false));
    Operator_LeftTrigger.onTrue(new ElevatorOffset(true));
    Operator_RightTrigger.onTrue(new ElevatorOffset(false));
    Operator_Dpad_West.onTrue(new CalibrationMode(true));
    Operator_Dpad_East.onTrue(new CalibrationMode(false));

    Operator_ButtonBack.onTrue(new Idle());
    Operator_ButtonStart.onTrue(() -> Elevator.hasOverridedLimitSwitches = true);

    Operator_LeftBumper.onTrue(new ResetOffset(Arm.getInstance()));
    Operator_RightBumper.onTrue(new ResetOffset(Tilter.getInstance()));

    Operator_Dpad_North.onTrue(new ClimbOffset(true));
    Operator_Dpad_South.onTrue(new ClimbOffset(false));
  }

  public static void configureBindings() {
    // driver controls
    configureDriverControls();

    // operator controls
    configureOperatorControls();
  }
}
