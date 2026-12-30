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

package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;

class LoggedTriggerTest {
    private boolean condition = false;

    @Test
    void followsItsConditionOncePerSchedulerRun() {
        assertTrue(HAL.initialize());
        LoggedTrigger trigger = new LoggedTrigger("Test/Trigger", () -> condition);
        assertFalse(trigger.getAsBoolean());

        condition = true;
        assertFalse(trigger.getAsBoolean(), "should only change when the scheduler runs");
        Scheduler.getDefault().run();
        assertTrue(trigger.getAsBoolean());

        condition = false;
        Scheduler.getDefault().run();
        assertFalse(trigger.getAsBoolean());
    }
}
