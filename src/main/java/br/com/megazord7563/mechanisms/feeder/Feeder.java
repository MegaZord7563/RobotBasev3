/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.feeder;

import br.com.megazord7563.constants.FeederConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.driverstation.RobotState;

/**
 * Feeder mechanism with three Kraken X60 rollers (one leader and two same-direction followers)
 * that move game pieces from the hopper into the launcher.
 *
 * <p>
 * Behavior is modeled as a Commands v3 {@link StateMachine}. Other code
 * requests a {@link WantedState}; the machine runs the matching
 * {@link SystemState}. The feeder has nothing to zero, so there is no homing:
 * the machine always starts in {@link SystemState#IDLE}.
 *
 * <p>
 * A request stays active until another one replaces it. The feeder never
 * stops by itself, so whoever requests {@link WantedState#SHOOT} or
 * {@link WantedState#OUTTAKE} must request {@link WantedState#IDLE} when the
 * action ends. The only automatic reset happens on disable.
 */
public class Feeder implements MechanismModel {
    /** States that other subsystems and commands can request. */
    public enum WantedState {
        /** Stop the rollers. */
        IDLE,
        /** Feed a game piece toward the launcher. */
        SHOOT,
        /** Eject a game piece out of the feeder. */
        OUTTAKE
    }

    /** States the mechanism is actually executing, logged for debugging. */
    public enum SystemState {
        IDLE,
        SHOOTING,
        OUTTAKING
    }

    private final FeederIO io;
    private final FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();
    private final StateMachine stateMachine = new StateMachine("Feeder");

    private WantedState wantedState = WantedState.IDLE;
    private int transitionCount = 0;
    private SystemState systemState = SystemState.IDLE;

    /** Timestamp (microseconds) of the last state entry. */
    private long stateEnteredTimestamp = Logger.getTimestamp();

    /** Last neutral mode commanded, for logging. */
    private String neutralMode = "UNKNOWN";

    /** Last open-loop output goal commanded, in the range [-1.0, 1.0]. */
    private double targetOutput = 0.0;

    /**
     * Creates the feeder and builds its state machine.
     *
     * @param io hardware abstraction for the feeder rollers
     */
    public Feeder(FeederIO io) {
        this.io = io;

        // 1. Define every state first.
        var idle = addState(SystemState.IDLE, loopCommand("Feeder Idle", this::applyIdle));
        var shooting = addState(SystemState.SHOOTING, loopCommand("Feeder Shooting", this::applyShoot));
        var outtaking = addState(SystemState.OUTTAKING, loopCommand("Feeder Outtaking", this::applyOuttake));

        // 2. Requests that can interrupt the current state.
        bind(idle, WantedState.IDLE, shooting, outtaking);
        bind(shooting, WantedState.SHOOT, idle, outtaking);
        bind(outtaking, WantedState.OUTTAKE, idle, shooting);

        stateMachine.setInitialState(idle);
    }

    /**
     * Permite a transição para {@code target} (quando {@code wanted} for pedido)
     * somente a partir dos estados em {@code sources}.
     */
    private void bind(StateMachine.State target, WantedState wanted, StateMachine.State... sources) {
        stateMachine.switchFromAny(sources).to(target).when(() -> wantedState == wanted);
    }

    /**
     * Adds a state to the machine and records {@code state} as the active
     * {@link SystemState} on entry.
     */
    private StateMachine.State addState(SystemState state, Command command) {
        var s = stateMachine.addState(command);
        s.onEnter(() -> {
            Logger.recordOutput("Feeder/Transition", systemState + " -> " + state + " (wanted=" + wantedState + ")");
            Logger.recordOutput("Feeder/TransitionCount", ++transitionCount);
            System.out.println("[Feeder] " + systemState + " -> " + state + " (wanted=" + wantedState + ")");
            systemState = state;
            stateEnteredTimestamp = Logger.getTimestamp();
        });
        return s;
    }

    /**
     * Builds a command that runs {@code action} every loop until the state machine
     * cancels it.
     */
    private Command loopCommand(String name, Runnable action) {
        return run(coroutine -> {
            while (true) {
                Logger.recordOutput("Feeder/ActiveCommand", name);
                action.run();
                coroutine.yield();
            }
        })
                .named(name);
    }

    // ------------------------------------------------------------------
    // State actions
    // ------------------------------------------------------------------

    /**
     * Stops the rollers. A zero-volt command is used instead of a neutral request so
     * that the rollers stop right away and the followers mirror the leader.
     */
    private void applyIdle() {
        commandOpenLoop(0.0);
    }

    /** Feeds a game piece toward the launcher. */
    private void applyShoot() {
        commandOpenLoop(FeederConstants.FEEDER_SHOOT_OUTPUT);
    }

    /** Ejects a game piece out of the feeder. */
    private void applyOuttake() {
        commandOpenLoop(FeederConstants.FEEDER_OUTTAKE_OUTPUT);
    }

    // ------------------------------------------------------------------
    // Logged IO commands
    // ------------------------------------------------------------------

    private void commandOpenLoop(double output) {
        targetOutput = Math.clamp(output, -1.0, 1.0);
        Logger.recordOutput("Feeder/Setpoints/Mode", "OPEN_LOOP");
        Logger.recordOutput("Feeder/Setpoints/OpenLoop", targetOutput);
        Logger.recordOutput("Feeder/Setpoints/Volts", targetOutput * 12.0);
        io.setOpenLoop(targetOutput);
    }

    // ------------------------------------------------------------------
    // Periodic
    // ------------------------------------------------------------------

    /** Updates IO inputs and logs telemetry. */
    @Override
    public void periodic() {
        // The state commands require this mechanism, and mechanisms are not
        // controllable while disabled, so the Scheduler cancels the whole state
        // machine on every disable. Schedule it again whenever the robot is enabled
        // (a no-op if it is already running).
        if (RobotState.isEnabled()) {
            Scheduler.getDefault().schedule(stateMachine);
        }

        io.updateInputs(inputs);
        Logger.processInputs("Feeder", inputs);

        // State
        Logger.recordOutput("Feeder/WantedState", wantedState);
        Logger.recordOutput("Feeder/SystemState", systemState);
        Logger.recordOutput("Feeder/TimeInStateSec", (Logger.getTimestamp() - stateEnteredTimestamp) * 1e-6);
        Logger.recordOutput("Feeder/Enabled", RobotState.isEnabled());
        Logger.recordOutput("Feeder/StateMachineRunning", Scheduler.getDefault().isRunning(stateMachine));
        Logger.recordOutput("Feeder/NeutralMode", neutralMode);

        // Targets and tracking
        Logger.recordOutput("Feeder/TargetOutput", targetOutput);
        Logger.recordOutput("Feeder/VelocityRadPerSec", getVelocityRadPerSec());
        Logger.recordOutput(
                "Feeder/AllMotorsConnected",
                inputs.leaderConnected && inputs.followerOneConnected && inputs.followerTwoConnected);
    }

    /**
     * Stops the feeder when the robot becomes disabled. The state machine is
     * cancelled on disable and restarts in {@link SystemState#IDLE}, so the wanted
     * state is reset too; otherwise a request held at disable time would start the
     * rollers again on the next enable.
     */
    @Override
    public void onDisable() {
        setWantedState(WantedState.IDLE);
        systemState = SystemState.IDLE;
        stateEnteredTimestamp = Logger.getTimestamp();
        applyIdle();
    }

    // ------------------------------------------------------------------
    // Public API
    // ------------------------------------------------------------------

    /**
     * Returns the state machine command. Schedule it once (for example at robot
     * init); it has no requirements of its own, so it cannot be used as a default
     * command.
     */
    public Command getStateMachine() {
        return stateMachine;
    }

    /**
     * Requests a new {@link WantedState}. Takes effect on the next scheduler loop.
     */
    public void setWantedState(WantedState wantedState) {
        if (wantedState != this.wantedState) {
            Logger.recordOutput("Feeder/WantedStateRequest", this.wantedState + " -> " + wantedState);
            System.out.println("[Feeder] wanted " + this.wantedState + " -> " + wantedState);
        }
        this.wantedState = wantedState;
    }

    /** Returns the most recently requested {@link WantedState}. */
    public WantedState getWantedState() {
        return wantedState;
    }

    /** Returns the {@link SystemState} the mechanism is currently executing. */
    public SystemState getSystemState() {
        return systemState;
    }

    /** Returns the measured leader roller velocity in radians per second. */
    public double getVelocityRadPerSec() {
        return inputs.leaderVelocityRadPerSec;
    }

    /** Returns the last open-loop output goal commanded, in the range [-1.0, 1.0]. */
    public double getTargetOutput() {
        return targetOutput;
    }

    /** Switches all feeder motors to brake mode. */
    public void setBrakeMode() {
        neutralMode = "BRAKE";
        io.setBrakeControl();
    }

    /** Switches all feeder motors to coast mode. */
    public void setCoastMode() {
        neutralMode = "COAST";
        io.setCoastControl();
    }
}
