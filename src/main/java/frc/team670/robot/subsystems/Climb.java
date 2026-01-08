package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.ClimbConstants.GEAR_RATIO;
import static frc.team670.robot.constants.ClimbConstants.MOTOR_ID;
import static frc.team670.robot.constants.ClimbConstants.downConfig;
import static frc.team670.robot.constants.ClimbConstants.upConfig;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.team670.libs.health.Health;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsytem;
import frc.team670.libs.utils.MustangMath;
import frc.team670.libs.utils.TalonFXUtils;
import frc.team670.robot.commands.MoveToRobotPosition;
import frc.team670.robot.constants.RobotPosition;

public class Climb extends KrakenSubsytem {

  private ClimbState climbState = ClimbState.STOW;

  private static Climb mInstance = null;

  public static synchronized Climb getInstance() {
    mInstance = mInstance == null ? new Climb() : mInstance;
    return mInstance;
  }

  private Climb() {
    final TalonFX motor = TalonFXUtils.construct(MOTOR_ID, upConfig);
    registerMotors(motor);
    getMotor().setPosition(0);
  }

  public void setClimbMode(ClimbState newState) {
    this.climbState = newState;

    TalonFXUtils.applyConfig(getMotor(), newState.config);

    setRawSetpoint(MustangMath.getRotationsFromDegrees(climbState.getPosition(), GEAR_RATIO));

    if (climbState == ClimbState.CLIMB) {
      new MoveToRobotPosition(RobotPosition.STOW).schedule();
    }
  }

  @Override
  public void debugSubsystem() {
    MustangNotifier.log("mode", climbState);
  }

  @Override
  protected void manageMotorMovement() {
    setMotorTargetToSetpoint();
  }

  @Override
  public Health checkHealth() {
    return Health.GREEN;
  }

  @Override
  protected void subsystemPeriodic() {}

  public enum ClimbState {
    STOW(10, upConfig),
    CLIMB(120, downConfig),
    REST(0, upConfig);

    private final double position;
    private final TalonFXConfiguration config;

    private ClimbState(double position, TalonFXConfiguration config) {
      this.position = position;
      this.config = config;
    }

    public double getPosition() {
      return this.position;
    }

    public TalonFXConfiguration getConfig() {
      return config;
    }
  }
}
