/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.constants;

import com.ctre.phoenix6.CANBus;
import com.team254.lib.drivers.CanDeviceId;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;

/**
 * Constants and hardware configuration for the
 * {@link br.com.megazord7563.mechanisms.feeder.Feeder} mechanism.
 *
 * <p>Values marked TODO are placeholders: measure or tune them on the real robot.
 */
public final class FeederConstants {
    private FeederConstants() {
    }

    /** SystemCore CAN bus instance bound to {@link CANPort#CAN_D1}. */
    public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_D1);

    /**
     * CAN device identifier for the feeder leader Kraken X60 motor.
     *
     * <p>TODO: {@link HoodConstants#HOOD_ID} is also 23 on this same bus. Two devices cannot share
     * an ID, so one of them must change before running on the real robot.
     */
    public static final CanDeviceId FEEDER_LEADER_ID = new CanDeviceId(23, CAN_BUS);

    /** CAN device identifier for the first feeder follower Kraken X60 motor. */
    public static final CanDeviceId FEEDER_FOLLOWER_ONE_ID = new CanDeviceId(24, CAN_BUS);

    /** CAN device identifier for the second feeder follower Kraken X60 motor. */
    public static final CanDeviceId FEEDER_FOLLOWER_TWO_ID = new CanDeviceId(25, CAN_BUS);

    /** Mechanical gear ratio, expressed as motor rotations per roller rotation. */
    public static final double FEEDER_GEAR_RATIO = 1.0;

    /** Equivalent WPILib motor model for the three Kraken X60 feeder motors. */
    public static final DCMotor FEEDER_MOTOR_MODEL = DCMotor.getKrakenX60(3);

    /** Estimated roller assembly moment of inertia in kg*m^2. */
    public static final double FEEDER_MOI_KG_M2 = 0.008;

    /** Supply current limit applied to each feeder motor, in amps. */
    public static final double FEEDER_SUPPLY_CURRENT_LIMIT_AMPS = 40.0;

    /** Open-loop output while feeding a game piece into the launcher, in the range [-1.0, 1.0]. */
    public static final double FEEDER_SHOOT_OUTPUT = 1.0;

    /** Open-loop output while ejecting a game piece from the feeder, in the range [-1.0, 1.0]. */
    public static final double FEEDER_OUTTAKE_OUTPUT = -0.25;
}
