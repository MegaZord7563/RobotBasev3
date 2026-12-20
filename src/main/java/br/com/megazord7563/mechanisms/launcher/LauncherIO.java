// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.launcher;

import org.littletonrobotics.junction.AutoLog;

/**
 * Defines the hardware interface for the launcher flywheel {@link Launcher}.
 *
 * <p>Provides methods for reading sensor data and controlling the flywheel motors, supporting both
 * real hardware and simulation implementations.
 */
public interface LauncherIO {

    /**
     * Stores the launcher mechanism's input data for logging and monitoring.
     *
     * <p>Automatically generates logging support through AdvantageKit.
     */
    @AutoLog
    public static class LauncherIOInputs {
        /** Whether the leader motor responded on the CAN bus. */
        public boolean leaderConnected = false;
        /** Leader flywheel position in rotations. */
        public double leaderPositionRot = 0.0;
        /** Leader flywheel velocity in rotations per second. */
        public double leaderVelocityRps = 0.0;
        /** Voltage applied to the leader motor. */
        public double leaderAppliedVolts = 0.0;
        /** Supply current drawn by the leader motor in amps. */
        public double leaderCurrentAmps = 0.0;

        /** Whether the aligned follower motor responded on the CAN bus. */
        public boolean alignedFollowerConnected = false;
        /** Aligned follower flywheel position in rotations. */
        public double alignedFollowerPositionRot = 0.0;
        /** Aligned follower flywheel velocity in rotations per second. */
        public double alignedFollowerVelocityRps = 0.0;
        /** Voltage applied to the aligned follower motor. */
        public double alignedFollowerAppliedVolts = 0.0;
        /** Supply current drawn by the aligned follower motor in amps. */
        public double alignedFollowerCurrentAmps = 0.0;

        /** Whether the first opposed follower motor responded on the CAN bus. */
        public boolean opposedFollowerOneConnected = false;
        /** First opposed follower flywheel position in rotations, normalized to flywheel direction. */
        public double opposedFollowerOnePositionRot = 0.0;
        /** First opposed follower flywheel velocity in rotations per second, normalized to flywheel direction. */
        public double opposedFollowerOneVelocityRps = 0.0;
        /** Voltage applied to the first opposed follower motor. */
        public double opposedFollowerOneAppliedVolts = 0.0;
        /** Supply current drawn by the first opposed follower motor in amps. */
        public double opposedFollowerOneCurrentAmps = 0.0;

        /** Whether the second opposed follower motor responded on the CAN bus. */
        public boolean opposedFollowerTwoConnected = false;
        /** Second opposed follower flywheel position in rotations, normalized to flywheel direction. */
        public double opposedFollowerTwoPositionRot = 0.0;
        /** Second opposed follower flywheel velocity in rotations per second, normalized to flywheel direction. */
        public double opposedFollowerTwoVelocityRps = 0.0;
        /** Voltage applied to the second opposed follower motor. */
        public double opposedFollowerTwoAppliedVolts = 0.0;
        /** Supply current drawn by the second opposed follower motor in amps. */
        public double opposedFollowerTwoCurrentAmps = 0.0;
    }

    /** Updates the input values with the latest data from the launcher hardware. */
    public default void updateInputs(LauncherIOInputs inputs) {}

    /** Sets the flywheel motor output using open-loop control in the range {@code [-1.0, 1.0]}. */
    public default void setOpenLoop(double output) {}

    /** Commands the flywheel to run at the specified velocity in rotations per second. */
    public default void setVelocity(double velocityRps) {}

    /** Enables brake neutral mode for the launcher motors. */
    public default void setBrakeControl() {}

    /** Enables coast neutral mode for the launcher motors. */
    public default void setCoastControl() {}
}
