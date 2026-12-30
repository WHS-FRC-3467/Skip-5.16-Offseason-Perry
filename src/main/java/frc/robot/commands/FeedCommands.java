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

package frc.robot.commands;

import static org.wpilib.units.Units.Seconds;

import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.tower.Tower;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.units.measure.Time;

/** Commands that move fuel with the tower and indexer together. */
public final class FeedCommands {
    private FeedCommands() {}

    /** Pulls fuel back out of the shooter until canceled. */
    public static Command eject(Tower tower, Indexer indexer) {
        return Command.parallel(tower.eject(), indexer.eject()).named("Eject Tower and Indexer");
    }

    /** Pushes fuel into the shooter until canceled. */
    public static Command shoot(Tower tower, Indexer indexer) {
        return Command.parallel(tower.shoot(), indexer.shoot()).named("Feed Shooter");
    }

    /**
     * Clears fuel away from the flywheel, waits for the shot to be ready, then starts feeding and
     * returns. Feeding goes on until the command that called this ends.
     *
     * @param coroutine the calling command's coroutine
     * @param tower the tower
     * @param indexer the indexer
     * @param ejectTime the longest to eject for; ejecting also ends as soon as the shot is ready
     * @param ready whether the shot is ready
     */
    public static void feedWhenReady(
            Coroutine coroutine, Tower tower, Indexer indexer, Time ejectTime, BooleanSupplier ready) {
        coroutine.fork(eject(tower, indexer).withTimeout(ejectTime));
        // Triggers update once per loop, so give this one a loop to see the shooter's new goal
        coroutine.yield();
        coroutine.waitUntil(ready);
        coroutine.fork(shoot(tower, indexer));
    }

    /**
     * Like {@link #feedWhenReady}, but always ejects for the full time.
     *
     * @param coroutine the calling command's coroutine
     * @param tower the tower
     * @param indexer the indexer
     * @param ready whether the shot is ready
     */
    public static void ejectThenFeedWhenReady(
            Coroutine coroutine, Tower tower, Indexer indexer, BooleanSupplier ready) {
        coroutine.await(eject(tower, indexer).withTimeout(Seconds.of(0.2)));
        coroutine.waitUntil(ready);
        coroutine.fork(shoot(tower, indexer));
    }
}
