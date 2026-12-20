/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.launcher;

import br.com.megazord7563.constants.LauncherConstants;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.team254.lib.drivers.Phoenix6Util;
import com.team254.lib.drivers.TalonFXFactory;
import static com.team254.lib.drivers.TalonUtil.*;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * Phoenix 6 hardware implementation of {@link LauncherIO} for SystemCore using Team 254 driver
 * utilities and WPILib 2027 alpha-8 types.
 *
 * <p>The three followers are permanent: every control request is sent to the leader only. Sending
 * a request to a follower would replace its {@link Follower} request and it would stop following.
 */
public class LauncherIOTalonFX implements LauncherIO {
    private final TalonFX leader;
    private final TalonFX alignedFollower;
    private final TalonFX opposedFollowerOne;
    private final TalonFX opposedFollowerTwo;

    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0);
    private final StaticBrake brakeRequest = new StaticBrake();
    private final CoastOut coastRequest = new CoastOut();

    private final MotorSignals leaderSignals;
    private final MotorSignals alignedFollowerSignals;
    private final MotorSignals opposedFollowerOneSignals;
    private final MotorSignals opposedFollowerTwoSignals;

    /** Groups the telemetry signals associated with one TalonFX. */
    private record MotorSignals(
            StatusSignal<Angle> position,
            StatusSignal<AngularVelocity> velocity,
            StatusSignal<Voltage> appliedVolts,
            StatusSignal<Current> current) {}

    /** Creates and configures the flywheel leader and its aligned and opposed followers. */
    public LauncherIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Feedback.SensorToMechanismRatio = LauncherConstants.LAUNCHER_GEAR_RATIO;
        config.CurrentLimits.SupplyCurrentLimit = LauncherConstants.LAUNCHER_SUPPLY_CURRENT_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.Slot0.kP = LauncherConstants.LAUNCHER_VELOCITY_KP;
        config.Slot0.kI = LauncherConstants.LAUNCHER_VELOCITY_KI;
        config.Slot0.kD = LauncherConstants.LAUNCHER_VELOCITY_KD;
        config.Slot0.kV = LauncherConstants.LAUNCHER_VELOCITY_KV;

        this.leader = TalonFXFactory.createDefaultTalon(LauncherConstants.LAUNCHER_LEADER_ID);
        this.alignedFollower = TalonFXFactory.createPermanentFollowerTalon(
                LauncherConstants.LAUNCHER_ALIGNED_FOLLOWER_ID, leader, MotorAlignmentValue.Aligned);
        this.opposedFollowerOne = TalonFXFactory.createPermanentFollowerTalon(
                LauncherConstants.LAUNCHER_OPPOSED_FOLLOWER_ONE_ID, leader, MotorAlignmentValue.Opposed);
        this.opposedFollowerTwo = TalonFXFactory.createPermanentFollowerTalon(
                LauncherConstants.LAUNCHER_OPPOSED_FOLLOWER_TWO_ID, leader, MotorAlignmentValue.Opposed);

        checkStickyFaults("launcher leader", leader);
        checkStickyFaults("launcher aligned follower", alignedFollower);
        checkStickyFaults("launcher opposed follower one", opposedFollowerOne);
        checkStickyFaults("launcher opposed follower two", opposedFollowerTwo);
        applyAndCheckConfiguration(leader, config);
        applyAndCheckConfiguration(alignedFollower, config);
        applyAndCheckConfiguration(opposedFollowerOne, config);
        applyAndCheckConfiguration(opposedFollowerTwo, config);
        Phoenix6Util.checkErrorAndRetry(
                () -> alignedFollower.setControl(new Follower(
                        LauncherConstants.LAUNCHER_LEADER_ID.getDeviceNumber(),
                        MotorAlignmentValue.Aligned)));
        Phoenix6Util.checkErrorAndRetry(
                () -> opposedFollowerOne.setControl(new Follower(
                        LauncherConstants.LAUNCHER_LEADER_ID.getDeviceNumber(),
                        MotorAlignmentValue.Opposed)));
        Phoenix6Util.checkErrorAndRetry(
                () -> opposedFollowerTwo.setControl(new Follower(
                        LauncherConstants.LAUNCHER_LEADER_ID.getDeviceNumber(),
                        MotorAlignmentValue.Opposed)));

        leaderSignals = createSignals(leader);
        alignedFollowerSignals = createSignals(alignedFollower);
        opposedFollowerOneSignals = createSignals(opposedFollowerOne);
        opposedFollowerTwoSignals = createSignals(opposedFollowerTwo);

        Phoenix6Util.checkErrorAndRetry(
                () -> BaseStatusSignal.setUpdateFrequencyForAll(
                        50.0,
                        leaderSignals.position(), leaderSignals.velocity(),
                        leaderSignals.appliedVolts(), leaderSignals.current(),
                        alignedFollowerSignals.position(), alignedFollowerSignals.velocity(),
                        alignedFollowerSignals.appliedVolts(), alignedFollowerSignals.current(),
                        opposedFollowerOneSignals.position(), opposedFollowerOneSignals.velocity(),
                        opposedFollowerOneSignals.appliedVolts(), opposedFollowerOneSignals.current(),
                        opposedFollowerTwoSignals.position(), opposedFollowerTwoSignals.velocity(),
                        opposedFollowerTwoSignals.appliedVolts(), opposedFollowerTwoSignals.current()));
        Phoenix6Util.checkErrorAndRetry(() -> leader.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> alignedFollower.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> opposedFollowerOne.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> opposedFollowerTwo.optimizeBusUtilization());
    }

    private static MotorSignals createSignals(TalonFX motor) {
        return new MotorSignals(
                motor.getPosition(),
                motor.getVelocity(),
                motor.getMotorVoltage(),
                motor.getSupplyCurrent());
    }

    /** Refreshes CAN signals and copies the latest telemetry into {@code inputs}. */
    @Override
    public void updateInputs(LauncherIOInputs inputs) {
        var status = BaseStatusSignal.refreshAll(
                leaderSignals.position(), leaderSignals.velocity(),
                leaderSignals.appliedVolts(), leaderSignals.current(),
                alignedFollowerSignals.position(), alignedFollowerSignals.velocity(),
                alignedFollowerSignals.appliedVolts(), alignedFollowerSignals.current(),
                opposedFollowerOneSignals.position(), opposedFollowerOneSignals.velocity(),
                opposedFollowerOneSignals.appliedVolts(), opposedFollowerOneSignals.current(),
                opposedFollowerTwoSignals.position(), opposedFollowerTwoSignals.velocity(),
                opposedFollowerTwoSignals.appliedVolts(), opposedFollowerTwoSignals.current());

        inputs.leaderConnected = status.isOK() && leader.isConnected();
        inputs.leaderPositionRot = leaderSignals.position().getValueAsDouble();
        inputs.leaderVelocityRps = leaderSignals.velocity().getValueAsDouble();
        inputs.leaderAppliedVolts = leaderSignals.appliedVolts().getValueAsDouble();
        inputs.leaderCurrentAmps = leaderSignals.current().getValueAsDouble();

        inputs.alignedFollowerConnected = alignedFollower.isConnected();
        inputs.alignedFollowerPositionRot = alignedFollowerSignals.position().getValueAsDouble();
        inputs.alignedFollowerVelocityRps = alignedFollowerSignals.velocity().getValueAsDouble();
        inputs.alignedFollowerAppliedVolts = alignedFollowerSignals.appliedVolts().getValueAsDouble();
        inputs.alignedFollowerCurrentAmps = alignedFollowerSignals.current().getValueAsDouble();

        // Opposed followers spin against the flywheel, so position and velocity are negated.
        inputs.opposedFollowerOneConnected = opposedFollowerOne.isConnected();
        inputs.opposedFollowerOnePositionRot = -opposedFollowerOneSignals.position().getValueAsDouble();
        inputs.opposedFollowerOneVelocityRps = -opposedFollowerOneSignals.velocity().getValueAsDouble();
        inputs.opposedFollowerOneAppliedVolts = opposedFollowerOneSignals.appliedVolts().getValueAsDouble();
        inputs.opposedFollowerOneCurrentAmps = opposedFollowerOneSignals.current().getValueAsDouble();

        inputs.opposedFollowerTwoConnected = opposedFollowerTwo.isConnected();
        inputs.opposedFollowerTwoPositionRot = -opposedFollowerTwoSignals.position().getValueAsDouble();
        inputs.opposedFollowerTwoVelocityRps = -opposedFollowerTwoSignals.velocity().getValueAsDouble();
        inputs.opposedFollowerTwoAppliedVolts = opposedFollowerTwoSignals.appliedVolts().getValueAsDouble();
        inputs.opposedFollowerTwoCurrentAmps = opposedFollowerTwoSignals.current().getValueAsDouble();
    }

    /** Commands open-loop voltage output on the leader; all followers mirror it. */
    @Override
    public void setOpenLoop(double output) {
        Phoenix6Util.checkErrorAndRetry(
                () -> leader.setControl(
                        voltageRequest.withOutput(Math.clamp(output, -1.0, 1.0) * 12.0)));
    }

    /** Commands the leader to the requested flywheel velocity; all followers mirror it. */
    @Override
    public void setVelocity(double velocityRps) {
        double targetVelocityRps = Math.max(0.0, velocityRps);
        Phoenix6Util.checkErrorAndRetry(
                () -> leader.setControl(velocityRequest.withVelocity(targetVelocityRps)));
    }

    /** Sets brake neutral mode on the leader; the followers keep following it. */
    @Override
    public void setBrakeControl() {
        Phoenix6Util.checkErrorAndRetry(() -> leader.setControl(brakeRequest));
    }

    /** Sets coast neutral mode on the leader; the followers keep following it. */
    @Override
    public void setCoastControl() {
        Phoenix6Util.checkErrorAndRetry(() -> leader.setControl(coastRequest));
    }
}
