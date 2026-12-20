// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.launcher;

import static br.com.megazord7563.constants.LauncherConstants.*;
import static br.com.megazord7563.constants.RobotConstants.*;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;

/** Physics-based simulation implementation of {@link LauncherIO}. */
public class LauncherIOSim implements LauncherIO {

    private final DCMotorSim flywheelSim;
    private final PIDController velocityController =
            new PIDController(LAUNCHER_VELOCITY_KP, LAUNCHER_VELOCITY_KI, LAUNCHER_VELOCITY_KD);

    private boolean closedLoop = false;
    private double targetVelocityRps = 0.0;
    private double appliedVolts = 0.0;

    /** Constructs the simulated flywheel plant from the launcher constants. */
    public LauncherIOSim() {
        var flywheelPlant = Models.singleJointedArmFromPhysicalConstants(
                LAUNCHER_MOTOR_MODEL, LAUNCHER_MOI_KG_M2, LAUNCHER_GEAR_RATIO);
        this.flywheelSim = new DCMotorSim(flywheelPlant, LAUNCHER_MOTOR_MODEL);
    }

    /** Advances the physics model and populates the logged inputs. */
    @Override
    public void updateInputs(LauncherIOInputs inputs) {
        if (closedLoop) {
            double measuredVelocityRps = Units.radiansToRotations(flywheelSim.getAngularVelocity());
            double pidVolts = velocityController.calculate(measuredVelocityRps, targetVelocityRps);
            double ffVolts = LAUNCHER_VELOCITY_KV * targetVelocityRps;
            appliedVolts = Math.clamp(pidVolts + ffVolts, -12.0, 12.0);
        }

        flywheelSim.setInputVoltage(appliedVolts);
        flywheelSim.update(LOOP_PERIOD_SECS);

        double positionRot = Units.radiansToRotations(flywheelSim.getAngularPosition());
        double velocityRps = Units.radiansToRotations(flywheelSim.getAngularVelocity());
        double currentPerMotor = flywheelSim.getCurrentDraw() / 4.0;

        inputs.leaderConnected = true;
        inputs.leaderPositionRot = positionRot;
        inputs.leaderVelocityRps = velocityRps;
        inputs.leaderAppliedVolts = appliedVolts;
        inputs.leaderCurrentAmps = currentPerMotor;

        inputs.alignedFollowerConnected = true;
        inputs.alignedFollowerPositionRot = positionRot;
        inputs.alignedFollowerVelocityRps = velocityRps;
        inputs.alignedFollowerAppliedVolts = appliedVolts;
        inputs.alignedFollowerCurrentAmps = currentPerMotor;

        inputs.opposedFollowerOneConnected = true;
        inputs.opposedFollowerOnePositionRot = positionRot;
        inputs.opposedFollowerOneVelocityRps = velocityRps;
        inputs.opposedFollowerOneAppliedVolts = -appliedVolts;
        inputs.opposedFollowerOneCurrentAmps = currentPerMotor;

        inputs.opposedFollowerTwoConnected = true;
        inputs.opposedFollowerTwoPositionRot = positionRot;
        inputs.opposedFollowerTwoVelocityRps = velocityRps;
        inputs.opposedFollowerTwoAppliedVolts = -appliedVolts;
        inputs.opposedFollowerTwoCurrentAmps = currentPerMotor;
    }

    /** Applies open-loop voltage demand to the simulated flywheel. */
    @Override
    public void setOpenLoop(double output) {
        closedLoop = false;
        velocityController.reset();
        appliedVolts = Math.clamp(output, -1.0, 1.0) * 12.0;
    }

    /** Enables closed-loop velocity simulation for the flywheel. */
    @Override
    public void setVelocity(double velocityRps) {
        closedLoop = true;
        targetVelocityRps = Math.max(0.0, velocityRps);
    }

    /** Stops the simulated flywheel motors by commanding zero output. */
    @Override
    public void setBrakeControl() {
        setOpenLoop(0.0);
    }

    /** Stops the simulated flywheel motors by commanding zero output. */
    @Override
    public void setCoastControl() {
        setOpenLoop(0.0);
    }
}
