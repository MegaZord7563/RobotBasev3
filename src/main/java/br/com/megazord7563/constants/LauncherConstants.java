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
 * {@link br.com.megazord7563.mechanisms.launcher.Launcher} mechanism.
 *
 * <p>The shooting velocity is not a constant: it comes from the shot calculation
 * ({@link br.com.megazord7563.lib.ShootCalculator}).
 *
 * <p>Values marked TODO are placeholders: measure or tune them on the real robot.
 */
public final class LauncherConstants {
    private LauncherConstants() {
    }

    /** SystemCore CAN bus instance bound to {@link CANPort#CAN_D1}. */
    public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_D1);

    /** CAN device identifier for the flywheel leader Kraken X60 motor. */
    public static final CanDeviceId LAUNCHER_LEADER_ID = new CanDeviceId(26, CAN_BUS);

    /** CAN device identifier for the aligned flywheel follower Kraken X60 motor. */
    public static final CanDeviceId LAUNCHER_ALIGNED_FOLLOWER_ID = new CanDeviceId(27, CAN_BUS);

    /** CAN device identifier for the first opposed flywheel follower Kraken X60 motor. */
    public static final CanDeviceId LAUNCHER_OPPOSED_FOLLOWER_ONE_ID = new CanDeviceId(28, CAN_BUS);

    /** CAN device identifier for the second opposed flywheel follower Kraken X60 motor. */
    public static final CanDeviceId LAUNCHER_OPPOSED_FOLLOWER_TWO_ID = new CanDeviceId(29, CAN_BUS);

    /** Mechanical gear ratio, expressed as motor rotations per flywheel rotation. */
    public static final double LAUNCHER_GEAR_RATIO = 1.0;

    /** Equivalent WPILib motor model for the four Kraken X60 flywheel motors. */
    public static final DCMotor LAUNCHER_MOTOR_MODEL = DCMotor.getKrakenX60(4);

    /** Estimated flywheel moment of inertia in kg*m^2. */
    public static final double LAUNCHER_MOI_KG_M2 = 0.004;

    /** Supply current limit applied to each launcher motor, in amps. */
    public static final double LAUNCHER_SUPPLY_CURRENT_LIMIT_AMPS = 40.0;

    /** Low-speed flywheel target in rotations per second. */
    public static final double LAUNCHER_LOW_SPEED_RPS = 20.0;

    /**
     * Velocity error tolerance used to consider the flywheel at its goal, in rotations per second.
     *
     * <p>TODO: placeholder, tune it on the real robot.
     */
    public static final double LAUNCHER_VELOCITY_TOLERANCE_RPS = 2.0;

    // ------------------------------------------------------------------
    // Velocity PID and feedforward
    // ------------------------------------------------------------------

    /** Velocity proportional gain in volts per rotation per second. */
    public static final double LAUNCHER_VELOCITY_KP = 0.11;

    /** Velocity integral gain in volts per rotation. */
    public static final double LAUNCHER_VELOCITY_KI = 0.0;

    /** Velocity derivative gain in volts per rotation per second squared. */
    public static final double LAUNCHER_VELOCITY_KD = 0.0;

    /** Velocity feedforward gain in volts per rotation per second. */
    public static final double LAUNCHER_VELOCITY_KV = 0.12;
}
