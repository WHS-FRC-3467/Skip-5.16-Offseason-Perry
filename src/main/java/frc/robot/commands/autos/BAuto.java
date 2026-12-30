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

package frc.robot.commands.autos;

import static org.wpilib.units.Units.Seconds;

import frc.lib.choreo.ChoreoTrajectory;
import java.io.IOException;
import java.util.List;
import lombok.Getter;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

/** Collects from the neutral zone and shoots, over and over until auto ends. */
public class BAuto implements AutoUtil.Auto {
    @Getter
    private final String name;

    private final ChoreoTrajectory first;
    private final ChoreoTrajectory repeat;

    /**
     * Loads the auto.
     *
     * @param mirrored false for the left side, true for the right
     * @throws IOException if its trajectories cannot be loaded
     */
    public BAuto(boolean mirrored) throws IOException {
        name = mirrored ? "BAuto-Right" : "BAuto-Left";
        var trajectories = AutoUtil.loadTrajectories(mirrored, "CURRENT_B1BadBalls", "CURRENT_B2");
        first = trajectories.get(0);
        repeat = trajectories.get(1);
    }

    // The steps inside the loop yield
    @SuppressWarnings("WPILib.CoroutineYieldInLoop")
    @Override
    public Command create(AutoUtil.AutoCtx ctx) {
        return AutoCommands.auto(ctx, name, c -> {
            AutoCommands.follow(c, ctx, first);
            while (true) {
                AutoCommands.shoot(c, ctx, Seconds.of(2.0));
                AutoCommands.follow(c, ctx, repeat);
            }
        });
    }

    @Override
    public List<Pose2d> getPoses() {
        return AutoUtil.posesOf(List.of(first, repeat));
    }
}
