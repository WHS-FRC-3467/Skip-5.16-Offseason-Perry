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

import java.util.function.DoubleSupplier;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/**
 * A number that can be changed from the dashboard even when {@link
 * frc.robot.Constants#TUNING_MODE} is off, for values the drive team sets between matches.
 */
public class AlwaysTunableNumber implements DoubleSupplier {
    private final TunableDouble number;

    /**
     * Creates a new AlwaysTunableNumber.
     *
     * @param dashboardKey key on the dashboard, under "TunableNumbers"
     * @param defaultValue value until the dashboard changes it
     */
    public AlwaysTunableNumber(String dashboardKey, double defaultValue) {
        number = Tunables.addDouble("TunableNumbers/" + dashboardKey, defaultValue);
    }

    /** Returns the current value. */
    public double get() {
        return number.get();
    }

    @Override
    public double getAsDouble() {
        return get();
    }
}
