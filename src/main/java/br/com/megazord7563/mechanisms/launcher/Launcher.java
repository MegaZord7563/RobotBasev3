/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.launcher;

import br.com.megazord7563.constants.LauncherConstants;
import br.com.megazord7563.lib.ShootCalculator;
import br.com.megazord7563.lib.framework.MechanismModel;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.driverstation.RobotState;

/**
 * Launcher mechanism: a flywheel driven by four Kraken X60 motors (one leader, one aligned
 * follower and two opposed followers).
 *
 * <p>
 * Behavior is modeled as a Commands v3 {@link StateMachine}. Other code
 * requests a {@link WantedState}; the machine runs the matching
 * {@link SystemState}. The flywheel has nothing to zero, so there is no homing:
 * the machine always starts in {@link SystemState#IDLE}.
 *
 * <p>
 * The velocity used by {@link SystemState#LOW_SPEED} is a constant. The
 * velocity used by {@link SystemState#SHOOTING} comes from the shooting
 * calculation. In {@link SystemState#IDLE} the motors coast instead of being
 * driven to zero, so the flywheel spins down on its own.
 *
 * <p>
 * A request stays active until another one replaces it. The only automatic
 * reset happens on disable.
 */
public class Launcher implements MechanismModel {
    /** States that other subsystems and commands can request. */
    public enum WantedState {
        /** Stop the flywheel (coast). */
        IDLE,
        /** Run the flywheel at its low-speed target. */
        LOW_SPEED,
        /** Run the flywheel at the velocity given by the shooting calculation. */
        SHOOT
    }

    /** States the mechanism is actually executing, logged for debugging. */
    public enum SystemState {
        IDLE,
        LOW_SPEED,
        SHOOTING
    }

    private final LauncherIO io;
    private final LauncherIOInputsAutoLogged inputs = new LauncherIOInputsAutoLogged();
    private final StateMachine stateMachine = new StateMachine("Launcher");

    private WantedState wantedState = WantedState.IDLE;
    private int transitionCount = 0;
    private SystemState systemState = SystemState.IDLE;

    /** Timestamp (microseconds) of the last state entry. */
    private long stateEnteredTimestamp = Logger.getTimestamp();

    /** Last neutral mode commanded, for logging. */
    private String neutralMode = "UNKNOWN";

    /** Last velocity goal commanded, in rotations per second. */
    private double targetVelocityRps = 0.0;

    /** Flywheel velocity (rps) computed for shooting, used by {@link SystemState#SHOOTING}. */
    private double shootingTargetVelocityRps = 0.0;

    /**
     * Creates the launcher and builds its state machine.
     *
     * @param io hardware abstraction for the flywheel motors
     */
    public Launcher(LauncherIO io) {
        this.io = io;

        // 1. Define every state first.
        var idle = addState(SystemState.IDLE, loopCommand("Launcher Idle", this::applyIdle));
        var lowSpeed = addState(SystemState.LOW_SPEED, loopCommand("Launcher Low Speed", this::applyLowSpeed));
        var shooting = addState(SystemState.SHOOTING, loopCommand("Launcher Shooting", this::applyShoot));

        // 2. Requests that can interrupt the current state.
        bind(idle, WantedState.IDLE, lowSpeed, shooting);
        bind(lowSpeed, WantedState.LOW_SPEED, idle, shooting);
        bind(shooting, WantedState.SHOOT, idle, lowSpeed);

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
            Logger.recordOutput("Launcher/Transition", systemState + " -> " + state + " (wanted=" + wantedState + ")");
            Logger.recordOutput("Launcher/TransitionCount", ++transitionCount);
            System.out.println("[Launcher] " + systemState + " -> " + state + " (wanted=" + wantedState + ")");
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
                Logger.recordOutput("Launcher/ActiveCommand", name);
                action.run();
                coroutine.yield();
            }
        })
                .named(name);
    }

    // ------------------------------------------------------------------
    // State actions
    // ------------------------------------------------------------------

    /** Lets the flywheel spin down freely. */
    private void applyIdle() {
        targetVelocityRps = 0.0;
        Logger.recordOutput("Launcher/Setpoints/Mode", "NEUTRAL");
        setCoastMode();
    }

    /** Runs the flywheel at the low-speed target. */
    private void applyLowSpeed() {
        commandVelocity(LauncherConstants.LAUNCHER_LOW_SPEED_RPS);
    }

    /** Runs the flywheel at the velocity computed for shooting. */
    private void applyShoot() {
        shootingTargetVelocityRps = Math.max(0.0, ShootCalculator.getInstance().getFlywheelSpeedRps());
        Logger.recordOutput("Launcher/ShootingTargetVelocityRps", shootingTargetVelocityRps);
        commandVelocity(shootingTargetVelocityRps);
    }

    // ------------------------------------------------------------------
    // Logged IO commands
    // ------------------------------------------------------------------

    private void commandVelocity(double velocityRps) {
        targetVelocityRps = Math.max(0.0, velocityRps);
        Logger.recordOutput("Launcher/Setpoints/Mode", "VELOCITY");
        Logger.recordOutput("Launcher/Setpoints/VelocityRps", targetVelocityRps);
        io.setVelocity(targetVelocityRps);
    }

    @SuppressWarnings("unused")
    private void commandOpenLoop(double output) {
        Logger.recordOutput("Launcher/Setpoints/Mode", "OPEN_LOOP");
        Logger.recordOutput("Launcher/Setpoints/OpenLoop", output);
        io.setOpenLoop(output);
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
        Logger.processInputs("Launcher", inputs);

        // State
        Logger.recordOutput("Launcher/WantedState", wantedState);
        Logger.recordOutput("Launcher/SystemState", systemState);
        Logger.recordOutput("Launcher/TimeInStateSec", (Logger.getTimestamp() - stateEnteredTimestamp) * 1e-6);
        Logger.recordOutput("Launcher/Enabled", RobotState.isEnabled());
        Logger.recordOutput("Launcher/StateMachineRunning", Scheduler.getDefault().isRunning(stateMachine));
        Logger.recordOutput("Launcher/NeutralMode", neutralMode);

        // Targets and tracking
        double velocityRps = getVelocityRps();
        Logger.recordOutput("Launcher/MeasuredVelocityRps", velocityRps);
        Logger.recordOutput("Launcher/TargetVelocityRps", targetVelocityRps);
        Logger.recordOutput("Launcher/ShootingTargetVelocityRps", shootingTargetVelocityRps);
        Logger.recordOutput("Launcher/VelocityErrorRps", velocityRps - targetVelocityRps);
        Logger.recordOutput("Launcher/AtGoal", isAtGoal());
        Logger.recordOutput(
                "Launcher/AllMotorsConnected",
                inputs.leaderConnected
                        && inputs.alignedFollowerConnected
                        && inputs.opposedFollowerOneConnected
                        && inputs.opposedFollowerTwoConnected);
    }

    /**
     * Stops the launcher when the robot becomes disabled. The state machine is
     * cancelled on disable and restarts in {@link SystemState#IDLE}, so the wanted
     * state is reset too; otherwise a request held at disable time would spin the
     * flywheel up again on the next enable.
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
            Logger.recordOutput("Launcher/WantedStateRequest", this.wantedState + " -> " + wantedState);
            System.out.println("[Launcher] wanted " + this.wantedState + " -> " + wantedState);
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

    /** Returns the measured flywheel velocity in rotations per second. */
    public double getVelocityRps() {
        return inputs.leaderVelocityRps;
    }

    /** Returns the last velocity goal commanded, in rotations per second. */
    public double getTargetVelocityRps() {
        return targetVelocityRps;
    }

    /** Returns the flywheel velocity computed for shooting, in rotations per second. */
    public double getShootingTargetVelocityRps() {
        return shootingTargetVelocityRps;
    }

    /**
     * Returns {@code true} if the flywheel is within tolerance of {@code targetRps}.
     */
    public boolean isVelocityAt(double targetRps) {
        return Math.abs(inputs.leaderVelocityRps - targetRps) <= LauncherConstants.LAUNCHER_VELOCITY_TOLERANCE_RPS;
    }

    /**
     * Returns {@code true} if the flywheel is within tolerance of the last velocity
     * goal. While idle the goal is zero, so a stopped flywheel is also at its goal;
     * check {@link #getSystemState()} when a shot needs a spinning flywheel.
     */
    public boolean isAtGoal() {
        return isVelocityAt(targetVelocityRps);
    }

    /** Switches all launcher motors to brake mode. */
    public void setBrakeMode() {
        neutralMode = "BRAKE";
        io.setBrakeControl();
    }

    /** Switches all launcher motors to coast mode. */
    public void setCoastMode() {
        neutralMode = "COAST";
        io.setCoastControl();
    }
}
