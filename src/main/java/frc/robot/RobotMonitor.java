package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.commands.aiming.HubAutoaim;
import frc.robot.commands.aiming.HubAutoaimSOTM;
import frc.robot.commands.aiming.FallbackHubAim;
import frc.robot.commands.aiming.FallbackPass;
import frc.robot.commands.aiming.PassAutoaim;
import frc.robot.commands.aiming.PassAutoaimSOTM;
import frc.robot.config.AutoaimConfig;
import frc.robot.config.ButtonBindings;
import frc.robot.config.FieldConfig;
import frc.robot.config.IntakeConfig.IntakeStates;
import frc.robot.config.LEDConfig.Range;
import frc.robot.config.LEDConfig.State;
import frc.robot.config.RollerConfigs.RollerStates;
import frc.robot.utils.MiscUtils;

import org.littletonrobotics.junction.Logger;

/**
 * For logging any combined data across several subsystems
 */
public class RobotMonitor extends SubsystemBase {

    private void applyLedState(Range range, State state) {
        if (!Robot.led.getRange().equals(range) || Robot.led.getState() != state) {
            Robot.led.setState(range, state);
        }
    }

    @Override
    public void periodic() {

        if (DriverStation.isDisabled()) {
            applyLedState(Range.STRIP, State.RAINBOW);
            return;
        }

        // Logging

        // add green leds logging for when fallback shots are spun up, not just autoaim
        boolean autoaimActive = MiscUtils.isScheduled(HubAutoaim.class, Robot.shooter) ||
            MiscUtils.isScheduled(HubAutoaimSOTM.class, Robot.shooter) ||
            MiscUtils.isScheduled(FallbackPass.class, Robot.shooter) ||
            MiscUtils.isScheduled(PassAutoaimSOTM.class, Robot.shooter);
        boolean autoaimReady = autoaimActive && Robot.swerve.getIsAimed() && Robot.hood.isStableState() && Robot.shooter.isStableState();

        Logger.recordOutput("General/Autoaim Flywheel Scalar", AutoaimConfig.getShooterVelocityScale());
        Logger.recordOutput("General/Autoaim Swerve OK", autoaimActive && Robot.swerve.getIsAimed());
        Logger.recordOutput("General/Autoaim Hood OK", autoaimActive && Robot.hood.isStableState());
        Logger.recordOutput("General/Autoaim Shooter OK", autoaimActive && Robot.shooter.isStableState());
        Logger.recordOutput("General/X Stance Active", Robot.swerve.getXStance());
        Logger.recordOutput("General/Distance To Hub",
            Robot.swerve.getPose().getTranslation().getDistance(FieldConfig.getAllianceHubTarget()));
        
        Logger.recordOutput("General/Autoaim Active", autoaimActive);
        Logger.recordOutput("General/Autoaim Ready", autoaimReady);


        // Actively shooting -> GREEN
        boolean activelyFeeding = Robot.rollerFloor.getCurrentCommand() == ButtonBindings.index
                || Robot.rollerFloor.getCurrentCommand() == ButtonBindings.indexAndShuffle;
        if (activelyFeeding) {
            applyLedState(Range.STRIP, State.GREEN);
        }

        // Autoaim, hood, swerve, shooter ready -> STROBE GREEN
        else if (autoaimReady) {
            applyLedState(Range.STRIP, State.STROBE_GREEN);
        }

        // Only Autoaim ready -> YELLOW
        else if (autoaimActive) {
            applyLedState(Range.STRIP, State.YELLOW);
        }

        // Intake running -> Strobe Red
        else if (Robot.intakePivot.getState() == IntakeStates.DEPLOYED){
            if (Robot.intakeRoller.getState() == RollerStates.INTAKE){
                applyLedState(Range.STRIP, State.STROBE_RED);
            } else {
                applyLedState(Range.STRIP, State.RED);

            }
        }

        // Robot idling -> BLUE
        else {
            applyLedState(Range.STRIP, State.BLUE);
        }
    }
}
