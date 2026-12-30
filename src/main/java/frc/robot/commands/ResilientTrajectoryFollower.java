/*
 * Copyright (C) 2026 Windham Windup
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If
 * not, see <https://www.gnu.org/licenses/>.
 */

package frc.robot.commands;

import frc.lib.choreo.ChoreoTrajectory;
import frc.lib.choreo.SwerveSample;
import frc.lib.util.FieldUtil;
import frc.lib.util.LoggedTunableBoolean;
import frc.lib.util.LoggedTunableNumber;
import frc.robot.FieldConstants;
import frc.robot.GlobalPoseEstimator;
import frc.robot.Targeting;
import frc.robot.Targeting.FieldRegion;
import frc.robot.subsystems.drive.Drive;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Coroutine;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

/**
 * Follows a trajectory, pausing it when the robot is knocked too far off the path and resuming once
 * the robot has caught up.
 *
 * <ul>
 *   <li><b>TRACKING</b>: trajectory time advances with the clock, and the robot drives with the
 *       trajectory's velocities plus PID correction.
 *   <li><b>RECOVERING</b>: trajectory time is frozen, and the robot drives to the frozen pose with
 *       PID alone. Entered only in the neutral zone.
 * </ul>
 *
 * <p>Event markers fire by trajectory time, so they wait during recovery too.
 */
public class ResilientTrajectoryFollower {
    private enum State {
        TRACKING,
        RECOVERING
    }

    private static final LoggedTunableNumber PAUSE_THRESHOLD_METERS =
            new LoggedTunableNumber("Auto/ResilientFollower/PauseThresholdMeters", 0.37);
    private static final LoggedTunableNumber RESUME_THRESHOLD_METERS =
            new LoggedTunableNumber("Auto/ResilientFollower/ResumeThresholdMeters", 0.15);
    private static final LoggedTunableNumber PAUSE_DEBOUNCE_SECONDS =
            new LoggedTunableNumber("Auto/ResilientFollower/PauseDebouncerSeconds", 0.25);

    /** Sim only: holds the robot still, as if it were pinned. */
    private static final LoggedTunableBoolean SIM_FORCE_STUCK =
            new LoggedTunableBoolean("Auto/ResilientFollower/SimForceStuck", false);
    /** Sim only: moves the robot sideways once each time this is turned on, as if it were hit. */
    private static final LoggedTunableBoolean SIM_NUDGE_OFF_PATH =
            new LoggedTunableBoolean("Auto/ResilientFollower/SimNudgeOffPath", false);

    private static final LoggedTunableNumber SIM_NUDGE_DISTANCE_METERS =
            new LoggedTunableNumber("Auto/ResilientFollower/SimNudgeDistanceMeters", 0.5);

    private static final LoggedTunableNumber TRANSLATION_KP =
            new LoggedTunableNumber("Drive/AutoTranslationPID/kP", 6.0);
    private static final LoggedTunableNumber TRANSLATION_KI =
            new LoggedTunableNumber("Drive/AutoTranslationPID/kI", 0.0);
    private static final LoggedTunableNumber TRANSLATION_KD =
            new LoggedTunableNumber("Drive/AutoTranslationPID/kD", 0.0);
    private static final LoggedTunableNumber THETA_KP = new LoggedTunableNumber("Drive/AutoThetaPID/kP", 8.0);
    private static final LoggedTunableNumber THETA_KI = new LoggedTunableNumber("Drive/AutoThetaPID/kI", 0.0);
    private static final LoggedTunableNumber THETA_KD = new LoggedTunableNumber("Drive/AutoThetaPID/kD", 0.1);

    private final GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();
    private final Drive drive;
    private final ChoreoTrajectory trajectory;
    private final Consumer<String> onEvent;

    private final PIDController xController =
            new PIDController(TRANSLATION_KP.get(), TRANSLATION_KI.get(), TRANSLATION_KD.get());
    private final PIDController yController =
            new PIDController(TRANSLATION_KP.get(), TRANSLATION_KI.get(), TRANSLATION_KD.get());
    private final PIDController thetaController = new PIDController(THETA_KP.get(), THETA_KI.get(), THETA_KD.get());

    private State state = State.TRACKING;
    private Debouncer pauseDebouncer = new Debouncer(PAUSE_DEBOUNCE_SECONDS.get());
    private double trajectoryTime = 0.0;
    private double totalPausedTime = 0.0;
    private int nextEvent = 0;
    private boolean previousNudge = SIM_NUDGE_OFF_PATH.get();

    private ResilientTrajectoryFollower(Drive drive, ChoreoTrajectory trajectory, Consumer<String> onEvent) {
        this.drive = drive;
        this.trajectory = FieldUtil.shouldFlip()
                ? trajectory.flipped(FieldConstants.FIELD_LENGTH, FieldConstants.FIELD_WIDTH)
                : trajectory;
        this.onEvent = onEvent;
        thetaController.enableContinuousInput(-Math.PI, Math.PI);
    }

    /**
     * Follows a trajectory from inside a command, returning once the robot is at its end. The
     * command must require the drive, and should stop it when canceled.
     *
     * @param coroutine the running command's coroutine
     * @param drive the drive subsystem
     * @param trajectory the trajectory, in the blue alliance frame
     * @param onEvent called with the name of each event marker as it is reached
     */
    public static void follow(Coroutine coroutine, Drive drive, ChoreoTrajectory trajectory, Consumer<String> onEvent) {
        new ResilientTrajectoryFollower(drive, trajectory, onEvent).run(coroutine);
    }

    private void run(Coroutine coroutine) {
        Logger.recordOutput("Odometry/Trajectory", trajectory.poses());
        double previousTimestamp = Timer.getTimestamp();
        do {
            double now = Timer.getTimestamp();
            step(now - previousTimestamp);
            previousTimestamp = now;
            coroutine.yield();
        } while (!isFinished());

        drive.stop();
        Logger.recordOutput("Odometry/Trajectory", new Pose2d[] {});
        Logger.recordOutput("Odometry/TrajectorySetpoint", new Pose2d());
        Logger.recordOutput("Auto/ResilientFollower/State", "DONE");
    }

    private void step(double dt) {
        applySimNudge();
        Pose2d pose = poseEstimator.getEstimatedPose();

        // Only time spent tracking advances the trajectory
        State previousState = state;
        updateState(errorTo(trajectory.sampleAt(trajectoryTime), pose));
        if (previousState == State.TRACKING) {
            trajectoryTime = Math.min(trajectoryTime + dt, trajectory.totalTime());
        } else {
            totalPausedTime += dt;
        }
        fireEvents();

        SwerveSample target = trajectory.sampleAt(trajectoryTime);
        ChassisVelocities velocity = new ChassisVelocities(
                xController.calculate(pose.getX(), target.x()),
                yController.calculate(pose.getY(), target.y()),
                thetaController.calculate(pose.getRotation().getRadians(), target.heading()));
        if (state == State.TRACKING) {
            velocity = velocity.plus(new ChassisVelocities(target.vx(), target.vy(), target.omega()));
        }
        if (RobotBase.isSimulation() && SIM_FORCE_STUCK.get()) {
            drive.stop();
        } else {
            drive.runVelocity(velocity.toRobotRelative(pose.getRotation()));
        }

        poseEstimator.setActiveTrajPose(target.pose());
        Logger.recordOutput("Odometry/TrajectorySetpoint", target.pose());
        Logger.recordOutput("Auto/ResilientFollower/State", state.name());
        Logger.recordOutput("Auto/ResilientFollower/TrajectoryTime", trajectoryTime);
        Logger.recordOutput("Auto/ResilientFollower/TotalPausedTime", totalPausedTime);
        Logger.recordOutput("Auto/ResilientFollower/TranslationalError", errorTo(target, pose));
    }

    private static double errorTo(SwerveSample target, Pose2d pose) {
        return pose.getTranslation().getDistance(target.pose().getTranslation());
    }

    private void updateState(double error) {
        switch (state) {
            case TRACKING -> {
                if (Targeting.getInstance().getFieldRegion() == FieldRegion.NEUTRAL_ZONE
                        && pauseDebouncer.calculate(error > PAUSE_THRESHOLD_METERS.get())) {
                    changeState(State.RECOVERING);
                }
            }
            case RECOVERING -> {
                if (error < RESUME_THRESHOLD_METERS.get()) {
                    // Start over, so a spike just after resuming does not pause again right away
                    pauseDebouncer = new Debouncer(PAUSE_DEBOUNCE_SECONDS.get());
                    changeState(State.TRACKING);
                }
            }
        }
    }

    private void changeState(State newState) {
        state = newState;
        xController.reset();
        yController.reset();
        thetaController.reset();
    }

    private void fireEvents() {
        var events = trajectory.events();
        while (nextEvent < events.size()
                && trajectoryTime >= events.get(nextEvent).timestamp()) {
            onEvent.accept(events.get(nextEvent).name());
            nextEvent++;
        }
    }

    private void applySimNudge() {
        // The simulation check keeps a stray dashboard write from moving the real robot's odometry
        boolean nudge = RobotBase.isSimulation() && SIM_NUDGE_OFF_PATH.get();
        if (nudge && !previousNudge) {
            Pose2d pose = poseEstimator.getEstimatedPose();
            Translation2d offset = new Translation2d(
                    SIM_NUDGE_DISTANCE_METERS.get(), pose.getRotation().plus(Rotation2d.CCW_90DEG));
            poseEstimator.resetPose(new Pose2d(pose.getTranslation().plus(offset), pose.getRotation()));
        }
        previousNudge = nudge;
    }

    private boolean isFinished() {
        return trajectoryTime >= trajectory.totalTime()
                && errorTo(trajectory.samples().getLast(), poseEstimator.getEstimatedPose())
                        < RESUME_THRESHOLD_METERS.get();
    }
}
