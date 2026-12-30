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

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.RotationsPerSecond;

import frc.lib.choreo.ChoreoTrajectory;
import frc.lib.util.FieldUtil;
import frc.robot.commands.autos.AutoUtil;
import frc.robot.commands.autos.BAuto;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

/** Runs the whole robot in simulation, in real time, and operates it with the controllers. */
class RobotContainerTest {
    private static final Scheduler scheduler = Scheduler.getDefault();
    private static final GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();
    private static final Targeting targeting = Targeting.getInstance();

    private static final long LOOP_NANOS = 20_000_000;
    private static long nextLoopNanos = 0;

    private static RobotContainer robot;
    private static XboxControllerSim driver;
    private static XboxControllerSim operator;

    @BeforeAll
    static void createRobot() {
        assertTrue(HAL.initialize());
        robot = new RobotContainer();
        driver = new XboxControllerSim(0);
        operator = new XboxControllerSim(1);
        DriverStationSim.setDsAttached(true);
    }

    @BeforeEach
    void enableTeleop() throws InterruptedException {
        enable(RobotMode.TELEOPERATED, AllianceStationID.BLUE_1);
    }

    @AfterEach
    void disable() throws InterruptedException {
        driver.setRightTrigger(0.0);
        driver.setLeftTrigger(0.0);
        driver.setXButton(false);
        operator.setYButton(false);
        run(3);
        DriverStationSim.setEnabled(false);
        run(3);
        scheduler.cancelAll();
    }

    private static void enable(RobotMode mode, AllianceStationID alliance) throws InterruptedException {
        DriverStationSim.setAllianceStationId(alliance);
        DriverStationSim.setRobotMode(mode);
        DriverStationSim.setEnabled(true);
        run(3);
    }

    private static void run(int loops) throws InterruptedException {
        for (int i = 0; i < loops; i++) {
            driver.notifyNewData();
            DriverStationSim.notifyNewData();
            scheduler.run();
            // Thread.sleep can overshoot by a whole loop on Windows, which makes the drive oscillate
            nextLoopNanos = Math.max(nextLoopNanos + LOOP_NANOS, System.nanoTime());
            while (System.nanoTime() < nextLoopNanos) {
                Thread.onSpinWait();
            }
        }
    }

    private static void runUntil(String what, double seconds, BooleanSupplier condition) throws InterruptedException {
        for (int i = 0; i < seconds * 50; i++) {
            run(1);
            if (condition.getAsBoolean()) {
                return;
            }
        }
        fail("Timed out waiting until " + what + ". Pose " + poseEstimator.getEstimatedPose() + ", running: "
                + scheduler.getRunningCommands() + ", target " + targeting.getTarget() + " at "
                + targeting.getAngleToTarget() + ", facing it: " + targeting.facingTarget.getAsBoolean()
                + ", flywheel ready: " + robot.shooter.isNearGoal.getAsBoolean() + " at "
                + robot.shooter.getLinearVelocity() + " of " + robot.shooter.getDesiredFlywheelLinearVelocity());
    }

    private static boolean isRunning(String name) {
        return scheduler.getRunningCommands().stream()
                .anyMatch(command -> command.name().equals(name));
    }

    private static boolean isFeeding() {
        return robot.tower.getSpeed() > 1.0 && robot.indexer.getVelocity().in(RotationsPerSecond) > 1.0;
    }

    private static boolean isFeedStopped() {
        return Math.abs(robot.tower.getSpeed()) < 0.5;
    }

    @Test
    void rightTriggerAimsShootsAndStops() throws InterruptedException {
        poseEstimator.resetPose(new Pose2d(2.0, 3.0, Rotation2d.ZERO));
        assertTrue(isRunning("Joystick Drive")
                || !scheduler.getRunningCommandsFor(robot.drive).isEmpty());

        driver.setRightTrigger(1.0);
        run(10);
        assertTrue(isRunning("Shoot at Target"));
        assertFalse(isFeeding(), "should not feed before the shot is ready");
        runUntil("feeding", 6.0, RobotContainerTest::isFeeding);
        assertTrue(robot.shooter.isNearGoal.getAsBoolean());
        double error = targeting
                .getAngleToTarget()
                .minus(poseEstimator.getEstimatedPose().getRotation())
                .getDegrees();
        assertEquals(0.0, error, 5.0, "not aimed at the hub");

        // A second shot button must neither replace the running shot nor stop it when released
        driver.setXButton(true);
        run(5);
        assertTrue(isRunning("Shoot at Target"));
        assertFalse(isRunning("Trench Shot"));
        driver.setXButton(false);
        run(5);
        assertTrue(isRunning("Shoot at Target"));
        // Nor may a lower-priority command take the tower
        driver.setLeftTrigger(1.0);
        run(5);
        driver.setLeftTrigger(0.0);
        run(5);
        assertTrue(isRunning("Shoot at Target"));
        assertTrue(isFeeding());

        driver.setRightTrigger(0.0);
        run(3);
        assertFalse(isRunning("Shoot at Target"));
        assertFalse(isRunning("Stop Shooting"));
        runUntil("the feed stops", 3.0, RobotContainerTest::isFeedStopped);
    }

    @Test
    void trenchShotWorksWithoutAiming() throws InterruptedException {
        driver.setXButton(true);
        runUntil("feeding", 6.0, RobotContainerTest::isFeeding);
        assertTrue(isRunning("Trench Shot"));
        run(25);
        assertTrue(robot.shooter.isNearGoal.getAsBoolean(), "flywheel did not hold its speed");
        assertTrue(isFeeding());
        driver.setXButton(false);
        runUntil("the feed stops", 3.0, RobotContainerTest::isFeedStopped);
    }

    @Test
    void leftTriggerIntakesAndBumperRetracts() throws InterruptedException {
        driver.setLeftTrigger(1.0);
        runUntil("intaking", 4.0, robot.intake::isIntaking);
        driver.setLeftTrigger(0.0);
        run(5);
        assertTrue(isRunning("Stop Intaking"));
        runUntil("the eject times out", 1.0, () -> !isRunning("Stop Intaking"));
        driver.setLeftBumperButton(true);
        run(2);
        driver.setLeftBumperButton(false);
        runUntil("retracted", 4.0, () -> robot.intake.getExtension().in(Inches) < 1.0);
    }

    @Test
    void autoFollowsItsFirstPathAndShootsOnEitherAlliance() throws Exception {
        for (boolean red : new boolean[] {false, true}) {
            DriverStationSim.setEnabled(false);
            enable(RobotMode.AUTONOMOUS, red ? AllianceStationID.RED_1 : AllianceStationID.BLUE_1);
            assertEquals(red, FieldUtil.shouldFlip());

            BAuto auto = new BAuto(red);
            ChoreoTrajectory first =
                    AutoUtil.loadTrajectories(red, "CURRENT_B1BadBalls").getFirst();
            Pose2d end = FieldUtil.apply(first.samples().getLast().pose());
            robot.getAutoHandler().select(auto);
            robot.getAutoHandler().startAuto();
            run(2);
            assertTrue(isRunning(auto.getName()));
            runUntil("intaking", 5.0, robot.intake::isIntaking);
            runUntil("the first shot", 9.0, () -> isRunning("Auto Shoot"));
            assertEquals(
                    0.0,
                    poseEstimator.getEstimatedPose().getTranslation().getDistance(end.getTranslation()),
                    0.3,
                    "did not finish the first path");
            runUntil("feeding", 2.0, RobotContainerTest::isFeeding);
            runUntil("the second path", 4.0, () -> !isRunning("Auto Shoot"));

            robot.getAutoHandler().cancelAuto();
            run(5);
            assertFalse(isRunning(auto.getName()));
        }
    }
}
