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

package frc.lib.choreo;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;

class ChoreoTrajectoryTest {
    private static final double DELTA = 1e-6;

    private static ChoreoTrajectory load(String name) throws IOException {
        return ChoreoTrajectory.load(Path.of("src/main/deploy/choreo", name + ".traj"), name);
    }

    @Test
    void readsSamplesAndEvents() throws IOException {
        ChoreoTrajectory trajectory = load("CURRENT_B1BadBalls");
        assertEquals(205, trajectory.samples().size());
        assertEquals(5.749, trajectory.totalTime(), 1e-3);
        SwerveSample start = trajectory.sampleAt(0.0);
        assertEquals(4.45292, start.x(), 1e-4);
        assertEquals(7.45197, start.y(), 1e-4);
        assertEquals(Math.PI / 2.0, start.heading(), 1e-4);
        assertEquals(
                List.of("ExtendIntake", "Spinup"),
                trajectory.events().stream().map(ChoreoTrajectory.Event::name).toList());
        assertEquals(4.105, trajectory.events().get(1).timestamp(), 1e-2);
    }

    @Test
    void everyDeployedTrajectoryLoads() throws IOException {
        try (var files = Files.list(Path.of("src/main/deploy/choreo"))) {
            List<String> names = files.map(file -> file.getFileName().toString())
                    .filter(file -> file.endsWith(".traj"))
                    .map(file -> file.substring(0, file.length() - ".traj".length()))
                    .toList();
            assertFalse(names.isEmpty());
            for (String name : names) {
                assertFalse(load(name).samples().isEmpty(), name);
            }
        }
    }

    @Test
    void reportsMissingFile() {
        assertThrows(IOException.class, () -> load("NotATrajectory"));
    }

    @Test
    void interpolatesTheShortWayAround() {
        var trajectory = new ChoreoTrajectory(
                "test",
                List.of(
                        new SwerveSample(0.0, 0.0, 0.0, Math.toRadians(170.0), 0.0, 0.0, 0.0),
                        new SwerveSample(1.0, 2.0, 4.0, Math.toRadians(-170.0), 1.0, 0.0, 0.0)),
                List.of());
        SwerveSample middle = trajectory.sampleAt(0.5);
        assertEquals(1.0, middle.x(), DELTA);
        assertEquals(2.0, middle.y(), DELTA);
        assertEquals(0.5, middle.vx(), DELTA);
        assertEquals(180.0, Math.abs(middle.pose().getRotation().getDegrees()), DELTA);
        assertEquals(2.0, trajectory.sampleAt(9.0).x(), DELTA);
    }

    @Test
    void mirrorsAndFlips() {
        SwerveSample sample = new SwerveSample(0.0, 1.0, 2.0, 0.5, 3.0, 4.0, 5.0);
        assertEquals(new SwerveSample(0.0, 1.0, 6.0, -0.5, 3.0, -4.0, -5.0), sample.mirrored(8.0));
        assertEquals(new SwerveSample(0.0, 15.0, 6.0, 0.5 + Math.PI, -3.0, -4.0, 5.0), sample.flipped(16.0, 8.0));
    }
}
