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

/** Sweeps the whole neutral zone, comes back over the bump to shoot, then goes out once more. */
public class FullNeutralAuto implements AutoUtil.Auto {
    @Getter
    private final String name = "FullNeutralAuto";

    private final List<ChoreoTrajectory> trajectories;

    /**
     * Loads the auto.
     *
     * @throws IOException if its trajectories cannot be loaded
     */
    public FullNeutralAuto() throws IOException {
        trajectories = AutoUtil.loadTrajectories(
                false, "CURRENT_FullNeutral1", "CURRENT_FullNeutral2", "CURRENT_FullNeutral3");
    }

    @Override
    public Command create(AutoUtil.AutoCtx ctx) {
        return AutoCommands.auto(ctx, name, c -> {
            AutoCommands.startDelay(c);
            AutoCommands.follow(c, ctx, trajectories.get(0));
            AutoCommands.bumpDelay(c);
            AutoCommands.follow(c, ctx, trajectories.get(1));
            AutoCommands.shoot(c, ctx, Seconds.of(2.0));
            AutoCommands.follow(c, ctx, trajectories.get(2));
            AutoCommands.shoot(c, ctx, Seconds.of(5.0));
        });
    }

    @Override
    public List<Pose2d> getPoses() {
        return AutoUtil.posesOf(trajectories);
    }
}
