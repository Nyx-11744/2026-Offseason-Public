package frc.robot.subsystems.intakepivot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.config.IntakeConfig;
import frc.robot.config.IntakeConfig.IntakeControl;
import frc.robot.config.IntakeConfig.IntakeStates;
import frc.robot.config.RobotConfig.RobotType;
import frc.robot.subsystems.intakepivot.real.IntakePivotReal;
import frc.robot.subsystems.intakepivot.sim.IntakePivotSim;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TunableInput;

/**
 * Subsystem code to handle our slapdown intake driven by a singular Kraken x60.
 * 
 * This code handles the movement of the pivot, not the intake roller on the end.
 */
public class IntakePivot extends SubsystemBase {
    private final IntakePivotIO io;
    private final IntakePivotDataAutoLogged data = new IntakePivotDataAutoLogged();
    private IntakeStates state = IntakeStates.STOW;

    private static ControlConfig config = IntakeControl.CONTROL_CONFIG.get();
    public static TunableInput<Double> kG = TunableInput.number("IntakePivot/kG", config.kG);
    public static TunableInput<Double> kP = TunableInput.number("IntakePivot/kP", config.kP);
    public static TunableInput<Double> kI = TunableInput.number("IntakePivot/kI", config.kI);
    public static TunableInput<Double> kD = TunableInput.number("IntakePivot/kD", config.kD);
    public static TunableInput<Double> kS = TunableInput.number("IntakePivot/kS", config.kS);
    public static TunableInput<Double> kV = TunableInput.number("IntakePivot/kV", config.kV);
    public static TunableInput<Double> kA = TunableInput.number("IntakePivot/kA", config.kA);
    public static TunableInput<Double> maxVel = TunableInput.number("IntakePivot/maxV", IntakeControl.MAX_VELOCITY);
    public static TunableInput<Double> maxAcc = TunableInput.number("IntakePivot/maxA", IntakeControl.MAX_ACCEL);

    public static TunableInput<Boolean> useTunableVoltage = TunableInput.bool("IntakePivot/Use Tunable Voltage", false);
    public static TunableInput<Double> tunableVoltage = TunableInput.number("IntakePivot/Tunable Voltage", 0);
    public static TunableInput<Boolean> useTunablePosition = TunableInput.bool("IntakePivot/Use Tunable Position", false);
    public static TunableInput<Double> tunablePosition = TunableInput.number("IntakePivot/Tunable Position", 0);

    private final LoggedMechanism2d mech = new LoggedMechanism2d(4, 4);
    public LoggedMechanismRoot2d root = mech.getRoot("IntakeRoot", 2.0, 1.5);
    private final LoggedMechanismLigament2d intakeLigament = root
            .append(new LoggedMechanismLigament2d("Intake", 1.5, state.angle.in(Degrees)));

    public IntakePivot() {
        if (MiscUtils.getRobotType() == RobotType.REAL) {
            io = new IntakePivotReal(data);
        } else {
            io = new IntakePivotSim(data);
        }

        setState(IntakeStates.STOW);
    }

    public IntakeStates getState() {
        return this.state;
    }

    public AngularVelocity getVelocity() {
        return data.velocity;
    }

    public Angle getAngle() {
        return data.angle;
    }

    public void setState(IntakeStates newState) {
        if (useTunableVoltage.get() || useTunablePosition.get())
            return;

        state = newState;
        io.setPosition(state.getAngle());
    }

    public boolean isStableState() {
        return MiscUtils.withinMargin(
                IntakeConfig.IntakeControl.ANGLE_TOLERANCE.in(Degrees),
                getAngle().in(Degrees),
                state.getAngle().in(Degrees))
                && MiscUtils.isStopped(getVelocity().in(RadiansPerSecond),
                        IntakeControl.ANGULAR_VELOCITY_TOLERANCE.in(RadiansPerSecond));
    }

    public void refreshTunables() {
        config
                .kP(kP.get())
                .kI(kI.get())
                .kD(kD.get())
                .kG(kG.get())
                .kS(kS.get())
                .kV(kV.get())
                .kA(kA.get());
        io.setMotionMagicConstraints(RadiansPerSecond.of(maxVel.get()), RadiansPerSecondPerSecond.of(maxAcc.get()));

        io.setConfig(config);
    }

    public void logData() {
        Logger.processInputs("intakepivot/", data);
        Logger.recordOutput("intakepivot/Desired Angle", state.getAngle().in(Radians));
        Logger.recordOutput("intakepivot/State", state.toString());
        Logger.recordOutput("intakepivot/Stable State", isStableState());
        Logger.recordOutput("intakepivot/Applied Voltage", data.appliedVolts);
        
    }

    public void updateMechanism() {
        intakeLigament.setAngle(data.angle);
        Logger.recordOutput("intakepivot/Mechanism", mech);
    }

    @Override
    public void periodic() {
        io.updateData();
        logData();
        refreshTunables();
        updateMechanism();

        if (useTunableVoltage.get())
            io.setVoltage(tunableVoltage.get());
        else if (useTunablePosition.get())
            io.setPosition(Radians.of(MathUtil.clamp(
                    tunablePosition.get(),
                    IntakeConfig.IntakeSpec.MIN_ANGLE.in(Radians),
                    IntakeConfig.IntakeSpec.MAX_ANGLE.in(Radians))));
    }
}
