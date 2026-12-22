package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.config.HoodConfig.HoodControl;
import frc.robot.config.HoodConfig.HoodSpecs;
import frc.robot.config.HoodConfig.HoodStates;
import frc.robot.config.RobotConfig.RobotType;
import frc.robot.subsystems.hood.real.HoodReal;
import frc.robot.subsystems.hood.sim.HoodSim;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.MiscUtils.ControlConfig;
import frc.robot.utils.TunableInput;

/**
 * Subsystem code for the adjustable hood on our shooter
 */
public class Hood extends SubsystemBase {
    private final HoodDataAutoLogged data = new HoodDataAutoLogged();
    private final HoodIO io;

    private static final ControlConfig config = HoodControl.CONTROL_CONFIG.get();

    private HoodStates state = HoodStates.STOW;
    private Angle targetPosition = HoodStates.STOW.angle;

    private final LoggedMechanism2d mech = new LoggedMechanism2d(2, 2);
    public LoggedMechanismRoot2d root = mech.getRoot("hoodRoot", 1, 1);
    public LoggedMechanismLigament2d lig = root
            .append(new LoggedMechanismLigament2d("Hood", 1, state.angle.in(Degrees)));

    public static TunableInput<Double> kP = TunableInput.number("Hood/kP", config.kP);
    public static TunableInput<Double> kI = TunableInput.number("Hood/kI", config.kI);
    public static TunableInput<Double> kD = TunableInput.number("Hood/kD", config.kD);
    public static TunableInput<Double> kS = TunableInput.number("Hood/kS", config.kS);
    public static TunableInput<Double> kG = TunableInput.number("Hood/kG", config.kG);

    public static TunableInput<Boolean> useTunableVoltage = TunableInput.bool("Hood/Use Tunable Voltage", false);
    public static TunableInput<Double> tunableVoltage = TunableInput.number("Hood/Tunable Volts", 0);
    public static TunableInput<Boolean> useTunablePosition = TunableInput.bool("Hood/Use Tunable Position", false);
    public static TunableInput<Double> tunablePosition = TunableInput.number("Hood/Tunable Position", 0);

    public static double velocityIncrease = 0;
    public static TunableInput<Double> tunableVelocityIncrease = TunableInput.number("Hood/Tunable Velocity Increase", velocityIncrease);

    public Hood() {
        if (MiscUtils.getRobotType() == RobotType.REAL) {
            io = new HoodReal(data);
        } else {
            io = new HoodSim(data);
        }

        io.setBrakeMode(HoodControl.BRAKE_MODE);
        io.setEncoderPosition(HoodSpecs.MIN_ANGLE);
    }

    // getters
    public Angle getAngle() {
        return data.angle;
    }

    public AngularVelocity getVelocity() {
        return data.velocity;
    }

    public double getAppliedVolts() {
        return data.appliedVolts;
    }

    public HoodStates getState() {
        return this.state;
    }

    public boolean isStableState() {
        return MiscUtils.withinMargin(
            HoodControl.POSITION_TOLERANCE.in(Degrees),
            getAngle().in(Degrees),
            targetPosition.in(Degrees))
            && MiscUtils.isStopped(getVelocity().in(RadiansPerSecond),
                    HoodControl.VELOCITY_TOLERANCE.in(RadiansPerSecond));
    }

    // setters

    public void setVoltage(double volts) {
        io.setVoltage(volts);
    }

    public void setState(HoodStates state) {
    if (useTunableVoltage.get() || useTunablePosition.get()) {
        return;
    }
    if (state.angle == null) {
        return; 
    }

    this.targetPosition = state.angle;
    this.state = state;
    io.setPosition(state.angle);
}

    public void setTargetPosition(Angle position) {
         if (useTunableVoltage.get() || useTunablePosition.get()) {
                return;
            }
        this.targetPosition = Radians.of(
                MathUtil.clamp(position.in(Radians),
                        HoodSpecs.MIN_ANGLE.in(Radians),
                        HoodSpecs.MAX_ANGLE.in(Radians)));

        this.state = HoodStates.AUTOAIM;
        io.setPosition(targetPosition);
    }

    public void refreshTunables() {
        config
                .kP(kP.get())
                .kI(kI.get())
                .kD(kD.get())
                .kS(kS.get())
                .kG(kG.get());

        io.setConfig(config);
    }

    public void updateMech() {
        lig.setAngle(getAngle());
        Logger.recordOutput("Hood/Mech2D", mech);
    }

    public void logData() {
        Logger.processInputs("Hood", data);
        Logger.recordOutput("Hood/State", state.toString());
        Logger.recordOutput("Hood/Desired Angle", this.targetPosition);
        velocityIncrease = tunableVelocityIncrease.get();
    }

    @Override
    public void periodic() {
        io.updateData();
        logData();
        refreshTunables();

        updateMech();

        if (useTunableVoltage.get()) {
            io.setVoltage(tunableVoltage.get());
        } else if (useTunablePosition.get()) {
            io.setPosition(Radians.of(MathUtil.clamp(
                    tunablePosition.get(),
                    HoodSpecs.MIN_ANGLE.in(Radians),
                    HoodSpecs.MAX_ANGLE.in(Radians))));
        }
        else {
            io.setPosition(targetPosition);
        }
    }
}
