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

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.GenericHID.RumbleType;

/**
 * An Xbox controller with rumble commands. The 2027 controller classes already apply a 0.1 deadband
 * to the sticks.
 */
public class CommandXboxControllerExtended extends CommandXboxController {
    private final GenericHID hid;

    /** True while both sticks are centered. */
    public final Trigger joysticksZeroed =
            new Trigger(() -> getLeftX() == 0.0 && getLeftY() == 0.0 && getRightX() == 0.0 && getRightY() == 0.0);

    /**
     * Constructs an extended Xbox controller.
     *
     * @param port the port the controller is plugged into
     */
    public CommandXboxControllerExtended(int port) {
        super(port);
        hid = getHID().getHID();
    }

    private void setRumble(double intensity) {
        Logger.recordOutput("Controllers/" + hid.getPort() + "/VibrationIntensity", intensity);
        hid.setRumble(RumbleType.LEFT_RUMBLE, intensity);
        hid.setRumble(RumbleType.RIGHT_RUMBLE, intensity);
    }

    /**
     * Rumbles the controller until the command ends. Requires no mechanism, so it also runs while
     * disabled.
     *
     * @param intensity rumble intensity from 0 to 1
     */
    public Command rumble(double intensity) {
        return Command.noRequirements(coroutine -> {
                    setRumble(intensity);
                    coroutine.park();
                })
                .whenExited(() -> setRumble(0.0))
                .named("Rumble");
    }
}
