package frc.team670.robot.auton;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.team670.libs.auton.AutoPath;
import frc.team670.libs.auton.ChoreoCommand;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.robot.OI;
import frc.team670.robot.OI.CORAL_SIDE;
import frc.team670.robot.commands.MoveToRobotPosition;
import frc.team670.robot.commands.claw.CoralIntake;
import frc.team670.robot.commands.claw.EjectCoralAuto;
import frc.team670.robot.commands.claw.IntakeCoralAuto;
import frc.team670.robot.commands.score.PrepareShootCoral;
import frc.team670.robot.constants.RobotPosition;
import frc.team670.robot.subsystems.Claw;
import frc.team670.robot.subsystems.Claw.Status;
import java.util.HashMap;
import java.util.Map;

public class Autos {

  private static final Map<String, AutoPath> autos = new HashMap<>();
  private static final SendableChooser<AutoPath> autoChooser = new SendableChooser<>();

  private static Command scoreCoral(
      String choreoPath, CORAL_SIDE coralSide, boolean inversePath, boolean isFirst) {
    return new SequentialCommandGroup(
        new ChoreoCommand(choreoPath, inversePath, OI.alliance, isFirst),
        new PrepareShootCoral(RobotPosition.L4, coralSide, true),
        new WaitCommand(0.5),
        new EjectCoralAuto());
  }

  private static Command intakeCoral(String choreoPath, boolean inversePath, boolean isFirst) {
    return new SequentialCommandGroup(
        new ParallelCommandGroup(
            new ChoreoCommand(choreoPath, inversePath, OI.alliance, isFirst), new CoralIntake()),
        new IntakeCoralAuto());
  }

  private static Command autoIdleClawAtStart() {
    return new InstantCommand(() -> Claw.getInstance().setClawMode(Status.IDLEAUTO));
  }

  public static Command getSelected() {
    MustangNotifier.log("Auto/got", true);
    return autoChooser.getSelected().compileAuto();
  }

  public static Command getNamed(String name) {
    MustangNotifier.log("Auto/got", true);
    return autos.get(name).compileAuto();
  }

  public static void initialize() {
    final AutoPath center = new AutoPath("center", autos::put);
    center.addCommands(
        autoIdleClawAtStart(),
        new MoveToRobotPosition(RobotPosition.STATION),
        new WaitCommand(2),
        scoreCoral("C, 1R", CORAL_SIDE.RIGHT, false, true),
        new WaitCommand(1),
        new MoveToRobotPosition(RobotPosition.STATION),
        new WaitCommand(2),
        new ChoreoCommand("moveBackFrom1R", false, OI.alliance, false),
        new MoveToRobotPosition(RobotPosition.ALGAE23),
        new WaitCommand(2),
        new ChoreoCommand("moveForwardTo1A", false, OI.alliance, false));

    final AutoPath left = new AutoPath("left", autos::put);
    left.addCommands(
        autoIdleClawAtStart(),
        new ParallelCommandGroup(
            scoreCoral("L, 5L", CORAL_SIDE.LEFT, false, true),
            new MoveToRobotPosition(RobotPosition.STATION)),
        intakeCoral("5L, SL", false, false),
        scoreCoral("SL, 5R", CORAL_SIDE.RIGHT, false, false),
        intakeCoral("5R, SL", false, false),
        scoreCoral("SL, 4L", CORAL_SIDE.LEFT, false, false));

    final AutoPath right = new AutoPath("right", autos::put);
    right.addCommands(
        autoIdleClawAtStart(),
        new ParallelCommandGroup(
            scoreCoral("L, 5L", CORAL_SIDE.RIGHT, true, true),
            new MoveToRobotPosition(RobotPosition.STATION)),
        intakeCoral("5L, SL", true, false),
        scoreCoral("SL, 5R", CORAL_SIDE.LEFT, true, false),
        intakeCoral("5R, SL", true, false),
        scoreCoral("SL, 4L", CORAL_SIDE.RIGHT, true, false));

    autoChooser.setDefaultOption("right", right);
    // by default AutoPath is added to this map when initalized
    autos.forEach(
        (name, path) -> {
          autoChooser.addOption(name, path);
        });

    SmartDashboard.putData("Auto Chooser", autoChooser);
  }
}
