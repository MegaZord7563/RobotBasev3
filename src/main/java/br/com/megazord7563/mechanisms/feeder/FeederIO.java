// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.feeder;

import org.littletonrobotics.junction.AutoLog;

/**
 * Defines the hardware interface for the feeder mechanism {@link Feeder}.
 *
 * <p>Provides methods for reading sensor data and controlling the feeder rollers, supporting both
 * real hardware and simulation implementations.
 */
public interface FeederIO {

    /**
     * Stores the feeder mechanism's input data for logging and monitoring.
     *
     * <p>Automatically generates logging support through AdvantageKit.
     */
    @AutoLog
    public static class FeederIOInputs {
        /** Whether the leader motor responded on the CAN bus. */
        public boolean leaderConnected = false;
        /** Leader motor angular position in radians. */
        public double leaderPositionRad = 0.0;
        /** Leader motor angular velocity in radians per second. */
        public double leaderVelocityRadPerSec = 0.0;
        /** Voltage applied to the leader motor. */
        public double leaderAppliedVolts = 0.0;
        /** Supply current drawn by the leader motor in amps. */
        public double leaderCurrentAmps = 0.0;

        /** Whether the first follower motor responded on the CAN bus. */
        public boolean followerOneConnected = false;
        /** First follower motor angular position in radians. */
        public double followerOnePositionRad = 0.0;
        /** First follower motor angular velocity in radians per second. */
        public double followerOneVelocityRadPerSec = 0.0;
        /** Voltage applied to the first follower motor. */
        public double followerOneAppliedVolts = 0.0;
        /** Supply current drawn by the first follower motor in amps. */
        public double followerOneCurrentAmps = 0.0;

        /** Whether the second follower motor responded on the CAN bus. */
        public boolean followerTwoConnected = false;
        /** Second follower motor angular position in radians. */
        public double followerTwoPositionRad = 0.0;
        /** Second follower motor angular velocity in radians per second. */
        public double followerTwoVelocityRadPerSec = 0.0;
        /** Voltage applied to the second follower motor. */
        public double followerTwoAppliedVolts = 0.0;
        /** Supply current drawn by the second follower motor in amps. */
        public double followerTwoCurrentAmps = 0.0;
    }

    /** Updates the input values with the latest data from the feeder hardware. */
    public default void updateInputs(FeederIOInputs inputs) {}

    /** Sets the feeder rollers output using open-loop control in the range {@code [-1.0, 1.0]}. */
    public default void setOpenLoop(double output) {}

    /** Enables brake neutral mode for the feeder motors. */
    public default void setBrakeControl() {}

    /** Enables coast neutral mode for the feeder motors. */
    public default void setCoastControl() {}
}
