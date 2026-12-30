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
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.simulation.DriverStationSim;

/** Runs the real robot program, with logging and dashboards, through every mode. */
class RobotTest {
    private static final AtomicReference<Throwable> crash = new AtomicReference<>();

    private static void runMode(RobotMode mode, boolean enabled) throws InterruptedException {
        DriverStationSim.setRobotMode(mode);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
        Thread.sleep(1000);
        assertNull(crash.get(), "robot program crashed");
    }

    /** Uses the auto chooser the way a dashboard does, over NetworkTables. */
    private static void chooseAutosFromTheDashboard() throws InterruptedException {
        var tables = NetworkTableInstance.getDefault();
        try (var tune = tables.getStringTopic("/Tunables/Auto Choices/selected/tune")
                        .publish();
                var options = tables.getStringArrayTopic("/Tunables/Auto Choices/options")
                        .subscribe(new String[0]);
                var ok = tables.getBooleanTopic("/Telemetry/Auto ChoicesIsOk").subscribe(true);
                var path = tables.getDoubleTopic("/Telemetry/Auto Pose Check/Inches from Start")
                        .subscribe(0.0)) {
            List<String> groups = List.of("No Value Selected", "Current", "Dcmp", "Other");
            assertEquals(groups, List.of(options.get()));
            assertFalse(ok.get());
            assertEquals(-1.0, path.get());

            choose(tune, "Dcmp");
            assertEquals(
                    List.of(
                            "No Value Selected",
                            "..",
                            "B-Left",
                            "B-Right",
                            "C1678Unsafe-Left",
                            "C1678Unsafe-Right",
                            "C1678Safe-Left",
                            "C1678Safe-Right"),
                    List.of(options.get()));
            assertFalse(ok.get());

            choose(tune, "C1678Safe-Right");
            assertTrue(ok.get());
            assertTrue(path.get() > 0.0, "no start pose for the selected auto");

            // Going back deselects
            choose(tune, "..");
            assertEquals(groups, List.of(options.get()));
            assertFalse(ok.get());
            assertEquals(-1.0, path.get());

            choose(tune, "Other");
            assertEquals(
                    List.of("No Value Selected", "..", "None", "Preload", "Wheel Radius Characterization"),
                    List.of(options.get()));
            choose(tune, "Preload");
            assertTrue(ok.get());
        }
    }

    private static void choose(StringPublisher tune, String name) throws InterruptedException {
        tune.set(name);
        Thread.sleep(300);
    }

    @Test
    void runsThroughEveryMode() throws InterruptedException {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        Robot robot = new Robot();
        Thread thread = new Thread(robot::startCompetition, "robot");
        thread.setDaemon(true);
        thread.setUncaughtExceptionHandler((t, e) -> {
            e.printStackTrace();
            crash.set(e);
        });
        thread.start();

        Thread.sleep(2000);
        chooseAutosFromTheDashboard();
        for (RobotMode mode : new RobotMode[] {RobotMode.AUTONOMOUS, RobotMode.TELEOPERATED, RobotMode.UTILITY}) {
            runMode(mode, true);
            runMode(mode, false);
        }
        assertTrue(thread.isAlive());
        robot.endCompetition();
        thread.join(3000);
        assertEquals(Thread.State.TERMINATED, thread.getState());
    }
}
