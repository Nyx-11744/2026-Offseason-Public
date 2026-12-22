package frc.robot;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.SetLEDState;
import frc.robot.commands.auto.AutoUtils;
import frc.robot.config.*;
import frc.robot.config.LEDConfig.Range;
import frc.robot.config.LEDConfig.State;
import frc.robot.config.RobotConfig.RobotType;
import frc.robot.config.RollerConfigs.RollerImplementations;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intakepivot.IntakePivot;
import frc.robot.subsystems.leds.LED;
import frc.robot.subsystems.roller.Roller;
import frc.robot.utils.MiscUtils;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.littletonrobotics.urcl.URCL;

public class Robot extends LoggedRobot {
  public static Swerve swerve;
  public static Hood hood;
  public static Vision vision;
  public static Roller shooter;
  public static Roller upperIndexerRoller;
  public static Roller intakeRoller;
  public static Roller rollerFloor;
  public static IntakePivot intakePivot;
  public static LED led;

  
  public static RobotMonitor monitor;

  public Robot() {

    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);

    switch (BuildConstants.DIRTY) {
      case 0 -> Logger.recordMetadata("GitDirty", "All changes committed");
      case 1 -> Logger.recordMetadata("GitDirty", "Uncomitted changes");
      default -> Logger.recordMetadata("GitDirty", "Unknown");
    }

    RobotType robotType = MiscUtils.getRobotType();
    Logger.recordOutput("Robot Type", robotType);
    Logger.recordOutput("Is Replay Mode?", MiscUtils.isReplay());

    switch (robotType) {
      case REAL -> {
        Logger.addDataReceiver(new NT4Publisher());
        Logger.addDataReceiver(new WPILOGWriter("/home/lvuser/logs/"));
      }
      case SIM -> {
        if (MiscUtils.isReplay()) {
          setUseTiming(false);
          String logPath = LogFileUtil.findReplayLog();
          Logger.setReplaySource(new WPILOGReader(logPath));
          Logger.addDataReceiver(new NT4Publisher());
          Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_replay")));
        } else {
          Logger.addDataReceiver(new NT4Publisher());
          Logger.addDataReceiver(new WPILOGWriter());
        }
      }
    }

    Logger.registerURCL(URCL.startExternal());
    Logger.start();
  }

  @Override
  public void robotInit() {
    swerve = new Swerve();
    hood = new Hood();
    vision = new Vision();
    shooter = new Roller(RollerImplementations.SHOOTER);
    upperIndexerRoller = new Roller(RollerImplementations.UPPER_INDEXER);
    rollerFloor = new Roller(RollerImplementations.ROLLER_FLOOR);
    intakeRoller = new Roller(RollerImplementations.INTAKE);
    intakePivot = new IntakePivot();
    monitor = new RobotMonitor();
    led = new LED();

    ButtonBindings.apply();
    AutoUtils.initAutoUtils();
    WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
    DriverStation.silenceJoystickConnectionWarning(true);

  }

  @Override
  public void robotPeriodic() {
    Logger.recordOutput("SystemStats/BatteryVoltage", RobotController.getBatteryVoltage());

    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {
    Robot.led.setState(Range.STRIP, LEDConfig.State.RAINBOW);
  }

  @Override
  public void disabledPeriodic() {
  }

  @Override
  public void disabledExit() {
  }

  @Override
  public void autonomousInit() {
    AutoUtils.runSelectedCommand();
    // Dont use ^ anymore. See AutoUtils.setupAutoTrigger()

    // In here should be just any special setup needed before auto starts
    // For example, if we do piece detection, maybe we would want to select a
    // different preset
  }

  @Override
  public void autonomousPeriodic() {
  }

  @Override
  public void autonomousExit() {

  }

  @Override
  public void teleopInit() {
    ButtonBindings.apply();
  }

  @Override
  public void teleopPeriodic() {
  }

  @Override
  public void teleopExit() {
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {
  }

  @Override
  public void testExit() {
  }

  @Override
  public void simulationInit() {
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
  }
}
