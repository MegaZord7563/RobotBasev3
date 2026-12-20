/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.feeder;

import br.com.megazord7563.constants.FeederConstants;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.team254.lib.drivers.Phoenix6Util;
import com.team254.lib.drivers.TalonFXFactory;
import static com.team254.lib.drivers.TalonUtil.*;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * Phoenix 6 hardware implementation of {@link FeederIO} for SystemCore using Team 254 driver
 * utilities and WPILib 2027 alpha-8 types.
 *
 * <p>The two followers are permanent: every control request is sent to the leader only. Sending a
 * request to a follower would replace its {@link Follower} request and it would stop following.
 */
public class FeederIOTalonFX implements FeederIO {
    private final TalonFX leader;
    private final TalonFX followerOne;
    private final TalonFX followerTwo;

    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final StaticBrake brakeRequest = new StaticBrake();
    private final CoastOut coastRequest = new CoastOut();

    private final MotorSignals leaderSignals;
    private final MotorSignals followerOneSignals;
    private final MotorSignals followerTwoSignals;

    /** Groups the telemetry signals associated with one TalonFX. */
    private record MotorSignals(
            StatusSignal<Angle> position,
            StatusSignal<AngularVelocity> velocity,
            StatusSignal<Voltage> appliedVolts,
            StatusSignal<Current> current) {}

    /** Creates and configures the feeder leader and its two same-direction followers. */
    public FeederIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Feedback.SensorToMechanismRatio = FeederConstants.FEEDER_GEAR_RATIO;
        config.CurrentLimits.SupplyCurrentLimit = FeederConstants.FEEDER_SUPPLY_CURRENT_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        this.leader = TalonFXFactory.createDefaultTalon(FeederConstants.FEEDER_LEADER_ID);
        this.followerOne = TalonFXFactory.createPermanentFollowerTalon(
                FeederConstants.FEEDER_FOLLOWER_ONE_ID, leader, MotorAlignmentValue.Aligned);
        this.followerTwo = TalonFXFactory.createPermanentFollowerTalon(
                FeederConstants.FEEDER_FOLLOWER_TWO_ID, leader, MotorAlignmentValue.Aligned);

        checkStickyFaults("feeder leader", leader);
        checkStickyFaults("feeder follower one", followerOne);
        checkStickyFaults("feeder follower two", followerTwo);
        applyAndCheckConfiguration(leader, config);
        applyAndCheckConfiguration(followerOne, config);
        applyAndCheckConfiguration(followerTwo, config);
        Phoenix6Util.checkErrorAndRetry(
                () -> followerOne.setControl(new Follower(
                        FeederConstants.FEEDER_LEADER_ID.getDeviceNumber(),
                        MotorAlignmentValue.Aligned)));
        Phoenix6Util.checkErrorAndRetry(
                () -> followerTwo.setControl(new Follower(
                        FeederConstants.FEEDER_LEADER_ID.getDeviceNumber(),
                        MotorAlignmentValue.Aligned)));

        leaderSignals = createSignals(leader);
        followerOneSignals = createSignals(followerOne);
        followerTwoSignals = createSignals(followerTwo);

        Phoenix6Util.checkErrorAndRetry(
                () -> BaseStatusSignal.setUpdateFrequencyForAll(
                        50.0,
                        leaderSignals.position(), leaderSignals.velocity(),
                        leaderSignals.appliedVolts(), leaderSignals.current(),
                        followerOneSignals.position(), followerOneSignals.velocity(),
                        followerOneSignals.appliedVolts(), followerOneSignals.current(),
                        followerTwoSignals.position(), followerTwoSignals.velocity(),
                        followerTwoSignals.appliedVolts(), followerTwoSignals.current()));
        Phoenix6Util.checkErrorAndRetry(() -> leader.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> followerOne.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> followerTwo.optimizeBusUtilization());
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
    public void updateInputs(FeederIOInputs inputs) {
        var status = BaseStatusSignal.refreshAll(
                leaderSignals.position(), leaderSignals.velocity(),
                leaderSignals.appliedVolts(), leaderSignals.current(),
                followerOneSignals.position(), followerOneSignals.velocity(),
                followerOneSignals.appliedVolts(), followerOneSignals.current(),
                followerTwoSignals.position(), followerTwoSignals.velocity(),
                followerTwoSignals.appliedVolts(), followerTwoSignals.current());

        inputs.leaderConnected = status.isOK() && leader.isConnected();
        inputs.leaderPositionRad = Units.rotationsToRadians(leaderSignals.position().getValueAsDouble());
        inputs.leaderVelocityRadPerSec =
                Units.rotationsToRadians(leaderSignals.velocity().getValueAsDouble());
        inputs.leaderAppliedVolts = leaderSignals.appliedVolts().getValueAsDouble();
        inputs.leaderCurrentAmps = leaderSignals.current().getValueAsDouble();

        inputs.followerOneConnected = followerOne.isConnected();
        inputs.followerOnePositionRad =
                Units.rotationsToRadians(followerOneSignals.position().getValueAsDouble());
        inputs.followerOneVelocityRadPerSec =
                Units.rotationsToRadians(followerOneSignals.velocity().getValueAsDouble());
        inputs.followerOneAppliedVolts = followerOneSignals.appliedVolts().getValueAsDouble();
        inputs.followerOneCurrentAmps = followerOneSignals.current().getValueAsDouble();

        inputs.followerTwoConnected = followerTwo.isConnected();
        inputs.followerTwoPositionRad =
                Units.rotationsToRadians(followerTwoSignals.position().getValueAsDouble());
        inputs.followerTwoVelocityRadPerSec =
                Units.rotationsToRadians(followerTwoSignals.velocity().getValueAsDouble());
        inputs.followerTwoAppliedVolts = followerTwoSignals.appliedVolts().getValueAsDouble();
        inputs.followerTwoCurrentAmps = followerTwoSignals.current().getValueAsDouble();
    }

    /** Commands open-loop voltage output on the leader; both followers mirror it. */
    @Override
    public void setOpenLoop(double output) {
        Phoenix6Util.checkErrorAndRetry(
                () -> leader.setControl(
                        voltageRequest.withOutput(Math.clamp(output, -1.0, 1.0) * 12.0)));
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
