package frc.robot.utils;

import java.util.Set;
import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController.Axis;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.config.ButtonBindings;
import frc.robot.config.RobotConfig.ControlMode;
import frc.robot.config.RobotConfig.Input;
import frc.robot.config.RobotConfig.RobotType;

public class BindUtils {

    public static Command rumble(CommandXboxController controller, int times) {
        return Commands.sequence(
            Commands.runOnce(() -> controller.getHID().setRumble(GenericHID.RumbleType.kBothRumble, 1.0)),
            Commands.waitSeconds(0.25),
            Commands.runOnce(() -> controller.getHID().setRumble(GenericHID.RumbleType.kBothRumble, 0.0)),
            Commands.waitSeconds(0.25)
        )
        .repeatedly()
        .until(() -> false)
        .withTimeout(times * 0.5)
        .finallyDo(() -> controller.getHID().setRumble(GenericHID.RumbleType.kBothRumble, 0.0));
    }

    public static boolean isPilotConnected() {
        return DriverStation.isJoystickConnected(Input.PILOT_PORT);
    }

    public static boolean isOperatorConnected() {
        return DriverStation.isJoystickConnected(Input.OPERATOR_PORT);
    }

  public static ControlMode getControlMode() {
    if (MiscUtils.getRobotType() == RobotType.SIM) {
      return ControlMode.SIM;
    }
    boolean pilot = isPilotConnected();
    boolean op = isOperatorConnected();
    if (pilot && op)
      return ControlMode.BOTH;
    if (pilot)
      return ControlMode.PILOT_ONLY;
    if (op)
      return ControlMode.OPERATOR_ONLY;
    return ControlMode.NONE;
  }

  public static CommandXboxController getActiveController() {
    ControlMode mode = getControlMode();

    switch (mode) {
      case OPERATOR_ONLY:
        return ButtonBindings.operator;
      default:
        return ButtonBindings.pilot;
    }
  }

  public static double getAxis(CommandXboxController ctl, Axis axis) {
    return applyDeadbandInternal(ctl.getRawAxis(axis.value));
  }

  public static double applyDeadbandInternal(double v) {
    return MathUtil.applyDeadband(v, Input.DEADBAND);
  }

  public static class Bind {
    private final Trigger trigger;

    boolean switchState = false;
    int cycleLength = -1;
    int cycleState = -1;

    private Bind(Trigger trigger) {
      this.trigger = trigger;
    }

    public static Bind button(Trigger trigger) {
      return new Bind(trigger);
    }

    public Bind onTrue(Command command) {
      trigger.onTrue(command);
      return this;
    }

    public Bind onTrue(Runnable runnable) {
      return onTrue(Commands.runOnce(runnable));
    }

    public Bind onFalse(Command command) {
      trigger.onFalse(command);
      return this;
    }

    public Bind onFalse(Runnable runnable) {
      return onFalse(Commands.runOnce(runnable));
    }

    public Bind whileHeld(Command command) {
      trigger.whileTrue(command);
      return this;
    }

    public Bind whileHeld(Runnable runnable) {
      return whileHeld(Commands.run(runnable));
    }

    public Bind toggleOnTrue(Command command) {
      trigger.toggleOnTrue(command);
      return this;
    }

    public Bind switchCommands(Command commandA, Command commandB) {
      trigger.onTrue(
          Commands.either(
              commandA,
              commandB,
              () -> {
                switchState = !switchState;
                return switchState;
              }));
      return this;
    }

    public Bind switchCommands(Runnable commandA, Runnable commandB) {
      switchCommands(Commands.runOnce(commandA), Commands.runOnce(commandB));
      return this;
    }

    public Bind cycleCommands(Command... commands) {
      cycleLength = commands.length;
      cycleState = -1;

      Supplier<Command> getCommand = () -> {
        cycleState = cycleState + 1;

        if (cycleState >= cycleLength) {
          cycleState = 0;
        }

        return commands[cycleState];
      };

      trigger.onTrue(Commands.defer(getCommand, Set.of()));

      return this;
    }

    // Add more binding types here as needed (e.g., toggleOnRelease, etc.)
  }
}
