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

/** The district championship autos: collect and shoot, alternating between two paths until auto ends. */
public class DcmpAuto implements AutoUtil.Auto {
    /** Which way the auto drives. All of them share their last path. */
    public enum Route {
        B("DCMP_B1", "DCMP_B2"),
        C1678_UNSAFE("DCMP_C16781", "DCMP_C16782"),
        C1678_SAFE("DCMP_C1678Safe1", "DCMP_C16782");

        private final String first;
        private final String second;

        Route(String first, String second) {
            this.first = first;
            this.second = second;
        }
    }

    @Getter
    private final String name;

    private final List<ChoreoTrajectory> trajectories;

    /**
     * Loads the auto.
     *
     * @param route which way to drive
     * @param mirrored false for the left side, true for the right
     * @throws IOException if its trajectories cannot be loaded
     */
    public DcmpAuto(Route route, boolean mirrored) throws IOException {
        name = "DCMP " + route + (mirrored ? " Right" : " Left");
        trajectories = AutoUtil.loadTrajectories(mirrored, route.first, route.second, "DCMP_C16783");
    }

    // The steps inside the loop yield
    @SuppressWarnings("WPILib.CoroutineYieldInLoop")
    @Override
    public Command create(AutoUtil.AutoCtx ctx) {
        return AutoCommands.auto(ctx, name, c -> {
            AutoCommands.follow(c, ctx, trajectories.get(0));
            while (true) {
                AutoCommands.shoot(c, ctx, Seconds.of(3.0));
                AutoCommands.follow(c, ctx, trajectories.get(1));
                AutoCommands.shoot(c, ctx, Seconds.of(5.0));
                AutoCommands.follow(c, ctx, trajectories.get(2));
            }
        });
    }

    @Override
    public List<Pose2d> getPoses() {
        return AutoUtil.posesOf(trajectories);
    }
}
