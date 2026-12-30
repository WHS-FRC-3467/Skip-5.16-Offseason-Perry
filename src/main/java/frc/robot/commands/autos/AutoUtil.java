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

import frc.lib.choreo.ChoreoTrajectory;
import frc.lib.util.FieldUtil;
import frc.robot.FieldConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.IntakeSuperstructure;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import frc.robot.subsystems.tower.Tower;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

public final class AutoUtil {
    private AutoUtil() {}

    /** One choice in the auto chooser. */
    public interface Auto {
        /** Creates the auto's command. It must work on either alliance, whichever was set when created. */
        Command create(AutoCtx ctx);

        /**
         * Returns the poses the auto drives through on the current alliance, starting with the pose the
         * robot must be placed at. Empty if the robot may start anywhere.
         */
        List<Pose2d> getPoses();

        String getName();
    }

    /** The subsystems autos use. */
    public record AutoCtx(
            Drive drive, Indexer indexer, IntakeSuperstructure intake, ShooterSuperstructure shooter, Tower tower) {}

    /**
     * Loads trajectories from the deploy directory.
     *
     * @param mirrored true to mirror them to the other side of our half of the field
     * @param names the trajectories' names in Choreo
     * @throws IOException if any of them is missing or invalid
     */
    public static List<ChoreoTrajectory> loadTrajectories(boolean mirrored, String... names) throws IOException {
        List<ChoreoTrajectory> trajectories = new ArrayList<>();
        for (String name : names) {
            ChoreoTrajectory trajectory = ChoreoTrajectory.load(name);
            trajectories.add(mirrored ? trajectory.mirrored(FieldConstants.FIELD_WIDTH) : trajectory);
        }
        return List.copyOf(trajectories);
    }

    /** Returns every pose of the trajectories in order, on the current alliance. */
    public static List<Pose2d> posesOf(List<ChoreoTrajectory> trajectories) {
        return trajectories.stream()
                .flatMap(trajectory -> Arrays.stream(FieldUtil.apply(trajectory.poses())))
                .toList();
    }
}
