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
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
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
