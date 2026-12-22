package frc.robot.config;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController.Axis;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Robot;
import frc.robot.commands.FullReset;
import frc.robot.commands.SetLEDState;
import frc.robot.commands.aiming.FallbackHubAim;
import frc.robot.commands.aiming.HubAutoaim;
import frc.robot.commands.aiming.FallbackPass;
import frc.robot.commands.hood.HoodStow;
import frc.robot.commands.indexer.Index;
import frc.robot.commands.indexer.ReverseIndex;
import frc.robot.commands.intake.RunIntake;
import frc.robot.commands.intake.Outtake;
import frc.robot.commands.intake.ShuffleIntake;
import frc.robot.commands.intake.TogglePivot;
import frc.robot.commands.swerve.TeleopCommand;
import frc.robot.commands.swerve.XStanceToggle;
import frc.robot.utils.BindUtils.Bind;
import frc.robot.utils.BindUtils;
import frc.robot.config.HoodConfig.HoodStates;
import frc.robot.config.LEDConfig.Range;
import frc.robot.config.LEDConfig.State;
import frc.robot.config.RobotConfig.ControlMode;
import frc.robot.config.RobotConfig.Input;

import org.littletonrobotics.junction.Logger;

public final class ButtonBindings {
  
  private static final Trigger hasDualControllers = new Trigger(() -> DriverStation.getJoystickType(1) > 1);

  public static final CommandXboxController pilot = new CommandXboxController(Input.PILOT_PORT);
  public static final CommandXboxController operator = new CommandXboxController(Input.OPERATOR_PORT);

  public static final Alert controllerAlert = new Alert("No controllers connected!", Alert.AlertType.kError);

  public static Command index = new Index();
  public static Command indexAndShuffle = new Index().alongWith(new ShuffleIntake());
  private static Command shuffleIntake = new ShuffleIntake();
  private static Command reverseIndex = new ReverseIndex();

  private static Command outtake = new Outtake();
  private static Command togglePivot = new TogglePivot();
  private static Command runIntake = new RunIntake();

  private static Command fallbackShot = new FallbackHubAim();

  private static Command hoodStow = new HoodStow();

  private static Command hubAutoaim = new HubAutoaim();
  private static Command manualPass = new FallbackPass();
  private static Command fullReset = new FullReset();
  private static Command xStanceToggle = new XStanceToggle();

  public static void twoControllerBindings(CommandXboxController piCtl, CommandXboxController opCtl) {
    // None, this robot is controlled by a single controller
  }

  public static void oneControllerBindings(CommandXboxController ctl) {
    // bindings when only one controller is connected

    Bind.button(ctl.a()).onTrue(togglePivot);
    Bind.button(ctl.b()).whileHeld(fallbackShot);
    Bind.button(ctl.x()).whileHeld(outtake);
    Bind.button(ctl.y()).whileHeld(hubAutoaim);

    Bind.button(ctl.start()).onTrue(Robot.swerve::reset);

    Bind.button(ctl.leftTrigger()).whileHeld(runIntake);
    Bind.button(ctl.rightTrigger()).whileHeld(indexAndShuffle);

   
    Bind.button(ctl.rightBumper()).whileHeld(manualPass);

    Bind.button(ctl.leftBumper()).onTrue(hoodStow);
    Bind.button(ctl.leftStick()).onTrue(xStanceToggle);

    Bind.button(ctl.povLeft()).whileHeld(shuffleIntake);
    Bind.button(ctl.povRight()).whileHeld(reverseIndex);

    Bind.button(ctl.povUp()).onTrue(() -> AutoaimConfig.setShooterVelocityScale(AutoaimConfig.getShooterVelocityScale() + 0.05));
    Bind.button(ctl.povDown()).onTrue(() -> AutoaimConfig.setShooterVelocityScale(AutoaimConfig.getShooterVelocityScale() - 0.05));

    // Bind.button(ctl.b()).onTrue(new SetLEDState(State.OFF));
    // Bind.button(ctl.x()).onTrue(new SetLEDState(State.RED));
    // Bind.button(ctl.a()).onTrue(new SetLEDState(new Range(8, 11), State.GREEN));
    // Bind.button(ctl.y()).onTrue(new SetLEDState(new Range(12, 15), State.BLUE));
    // Bind.button(ctl.povUp()).onTrue(new SetLEDState(Range.ALL, State.RAINBOW));
    // Bind.button(ctl.povDown()).onTrue(new SetLEDState(Range.ALL, State.STROBE_RED));
    // Bind.button(ctl.povLeft()).onTrue(new SetLEDState(Range.CANDLE, State.BLUE));
    // Bind.button(ctl.povRight()).onTrue(new SetLEDState(Range.STRIP, State.GREEN));
    
  }

  public static void simBindings(CommandXboxController piCtl, CommandXboxController opCtl) {
    Bind.button(piCtl.start()).onTrue(Robot.swerve::reset);
    // Bind.button(piCtl.a()).whileHeld(new AutoAim());


    // Bind.button(piCtl.x()).onTrue(new RunIntake());
    Bind.button(piCtl.y()).whileHeld(hubAutoaim);

    // Command runIntake = new RunIntake().andThen(Commands.none());
    // Command stowIntake = new StowIntake().andThen(Commands.none());

    Bind.button(opCtl.povUp()).onTrue(() -> AutoaimConfig.setShooterVelocityScale(AutoaimConfig.getShooterVelocityScale() + 0.05));
    Bind.button(opCtl.povDown()).onTrue(() -> AutoaimConfig.setShooterVelocityScale(AutoaimConfig.getShooterVelocityScale() - 0.05));
    
    Bind.button(piCtl.x()).onTrue(hoodStow);
    // Bind.button(piCtl.y()).onTrue(fallbackShot);
    
    Bind.button(piCtl.a()).whileHeld(index);
    Bind.button(piCtl.b()).whileHeld(reverseIndex);
    Bind.button(piCtl.leftStick()).onTrue(xStanceToggle);
  
    // // intake
    //Bind.button(piCtl.leftBumper()).whileHeld(intake);
    //Bind.button(piCtl.rightBumper()).whileHeld(outtake);
    //Bind.button(piCtl.x()).onTrue(new MoveToGoal(IntakeConfig.IntakeStates.STOW));
    //Bind.button(piCtl.y()).onTrue(new MoveToGoal(IntakeConfig.IntakeStates.DEPLOYED));
  }

  public static void setDefaultCommands() {
    ControlMode mode = BindUtils.getControlMode();

    switch (mode) {
      // case BOTH, PILOT_ONLY, SIM -> {}
      default -> {
        Robot.swerve.setDefaultCommand(
            new TeleopCommand(
                () -> BindUtils.getAxis(pilot, Axis.kLeftX),
                () -> BindUtils.getAxis(pilot, Axis.kLeftY),
                () -> BindUtils.getAxis(pilot, Axis.kRightX)));
      }
    }
  }

  private static boolean onChangeRegistered = false;
  private static ControlMode lastAppliedMode = null;

  public static void apply() {
    if (!onChangeRegistered) {
      hasDualControllers.onChange(Commands.runOnce(ButtonBindings::apply));
      onChangeRegistered = true;
    }

    ControlMode mode = BindUtils.getControlMode();
    if (mode == lastAppliedMode) {
      return;
    }
    lastAppliedMode = mode;

    setDefaultCommands();

    switch (mode) {
      case BOTH -> twoControllerBindings(pilot, operator);
      case PILOT_ONLY -> oneControllerBindings(pilot);
      case OPERATOR_ONLY -> oneControllerBindings(operator);
      case SIM -> simBindings(pilot, operator);
      case NONE -> {
      }
    }

    controllerAlert.set(mode == ControlMode.NONE);
    Logger.recordOutput("Controllers/ControlMode", mode);
  }
}
