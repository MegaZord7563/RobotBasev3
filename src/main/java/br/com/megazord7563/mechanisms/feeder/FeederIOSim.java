// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.feeder;

import static br.com.megazord7563.constants.FeederConstants.*;
import static br.com.megazord7563.constants.RobotConstants.*;

import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/** Physics-based simulation implementation of {@link FeederIO}. */
public class FeederIOSim implements FeederIO {

    private final DCMotorSim rollersSim;

    private double appliedVolts = 0.0;

    /** Constructs the simulated roller plant from the feeder constants. */
    public FeederIOSim() {
        var rollersPlant = Models.singleJointedArmFromPhysicalConstants(
                FEEDER_MOTOR_MODEL, FEEDER_MOI_KG_M2, FEEDER_GEAR_RATIO);
        this.rollersSim = new DCMotorSim(rollersPlant, FEEDER_MOTOR_MODEL);
    }

    /** Advances the physics model and populates the logged inputs. */
    @Override
    public void updateInputs(FeederIOInputs inputs) {
        rollersSim.setInputVoltage(appliedVolts);
        rollersSim.update(LOOP_PERIOD_SECS);

        double positionRad = rollersSim.getAngularPosition();
        double velocityRadPerSec = rollersSim.getAngularVelocity();
        double currentPerMotor = rollersSim.getCurrentDraw() / 3.0;

        inputs.leaderConnected = true;
        inputs.leaderPositionRad = positionRad;
        inputs.leaderVelocityRadPerSec = velocityRadPerSec;
        inputs.leaderAppliedVolts = appliedVolts;
        inputs.leaderCurrentAmps = currentPerMotor;

        inputs.followerOneConnected = true;
        inputs.followerOnePositionRad = positionRad;
        inputs.followerOneVelocityRadPerSec = velocityRadPerSec;
        inputs.followerOneAppliedVolts = appliedVolts;
        inputs.followerOneCurrentAmps = currentPerMotor;

        inputs.followerTwoConnected = true;
        inputs.followerTwoPositionRad = positionRad;
        inputs.followerTwoVelocityRadPerSec = velocityRadPerSec;
        inputs.followerTwoAppliedVolts = appliedVolts;
        inputs.followerTwoCurrentAmps = currentPerMotor;
    }

    /** Applies open-loop voltage demand to the simulated rollers. */
    @Override
    public void setOpenLoop(double output) {
        appliedVolts = Math.clamp(output, -1.0, 1.0) * 12.0;
    }

    /** Stops the simulated feeder motors by commanding zero output. */
    @Override
    public void setBrakeControl() {
        setOpenLoop(0.0);
    }

    /** Stops the simulated feeder motors by commanding zero output. */
    @Override
    public void setCoastControl() {
        setOpenLoop(0.0);
    }
}
