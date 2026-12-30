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

package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

import org.junit.jupiter.api.Test;

class SkidDetectionTest {
    private static boolean[] find(double... speeds) {
        return Drive.findSkiddingWheels(speeds, 0.15, 1.35);
    }

    @Test
    void ignoresNormalDriving() {
        assertArrayEquals(new boolean[] {false, false, false, false}, find(2.0, 2.1, 1.9, 2.0));
    }

    @Test
    void flagsFastAndSlowWheels() {
        assertArrayEquals(new boolean[] {true, false, false, false}, find(6.0, 2.0, 2.0, 2.0));
        assertArrayEquals(new boolean[] {false, false, true, false}, find(2.0, 2.0, 0.5, 2.0));
    }

    @Test
    void flagsNothingWhenNearlyStopped() {
        assertArrayEquals(new boolean[] {false, false, false, false}, find(0.5, 0.05, 0.05, 0.05));
    }
}
