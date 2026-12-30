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

import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Trigger;

/**
 * A {@link Trigger} that logs its state to AdvantageKit whenever it changes.
 *
 * <p>Like every Commands v3 trigger, the condition is evaluated once per scheduler run, and {@link
 * #getAsBoolean()} returns that result. It is false until the scheduler has run once.
 *
 * <pre>{@code
 * public final LoggedTrigger broken = new LoggedTrigger("BeamBreak/Broken", beamBreak::isBroken);
 * }</pre>
 */
public class LoggedTrigger extends Trigger {
    /**
     * Creates a new LoggedTrigger.
     *
     * @param name the AdvantageKit log key
     * @param condition the condition to evaluate
     */
    public LoggedTrigger(String name, BooleanSupplier condition) {
        super(new LoggingBooleanSupplier(name, condition));
    }

    private static final class LoggingBooleanSupplier implements BooleanSupplier {
        private final String key;
        private final BooleanSupplier condition;
        private boolean lastState = false;
        private boolean initialized = false;

        private LoggingBooleanSupplier(String key, BooleanSupplier condition) {
            this.key = key;
            this.condition = condition;
        }

        @Override
        public boolean getAsBoolean() {
            boolean state = condition.getAsBoolean();
            if (!initialized || state != lastState) {
                Logger.recordOutput(key, state);
                lastState = state;
                initialized = true;
            }
            return state;
        }
    }
}
