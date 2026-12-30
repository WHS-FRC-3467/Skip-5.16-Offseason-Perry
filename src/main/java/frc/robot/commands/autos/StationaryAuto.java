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

import frc.robot.commands.DriveCommands;
import java.util.List;
import java.util.function.Function;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

/** An auto that follows no path, so the robot may start anywhere. */
public record StationaryAuto(String name, Function<AutoUtil.AutoCtx, Command> factory) implements AutoUtil.Auto {
    /** Does nothing. */
    public static StationaryAuto none() {
        return new StationaryAuto("None", ctx -> Command.noRequirements(c -> {}).named("None"));
    }

    /** Shoots the preloaded fuel from wherever the robot is. */
    public static StationaryAuto preload() {
        return new StationaryAuto(
                "Preload", ctx -> AutoCommands.auto(ctx, "Preload", c -> AutoCommands.shoot(c, ctx, Seconds.of(10.0))));
    }

    /** Spins in place to measure the wheel radius. Reports the result when auto ends. */
    public static StationaryAuto wheelRadiusCharacterization() {
        return new StationaryAuto(
                "Wheel Radius Characterization", ctx -> DriveCommands.wheelRadiusCharacterization(ctx.drive()));
    }

    @Override
    public Command create(AutoUtil.AutoCtx ctx) {
        return factory.apply(ctx);
    }

    @Override
    public List<Pose2d> getPoses() {
        return List.of();
    }

    @Override
    public String getName() {
        return name;
    }
}
