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

import io.avaje.jsonb.Jsonb;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Filesystem;

/**
 * A swerve trajectory read from a Choreo {@code .traj} file.
 *
 * <p>ChoreoLib has no release for WPILib 2027 beta 1 yet, so this reads the files Choreo saves
 * directly. It covers what following a path needs: samples, event markers, mirroring and flipping.
 * Module forces, accelerations and splits are ignored. Replace it with ChoreoLib once that supports
 * this WPILib.
 *
 * @param name the file name without its extension
 * @param samples the samples in time order, blue alliance frame; never empty
 * @param events the event markers in time order
 */
public record ChoreoTrajectory(String name, List<SwerveSample> samples, List<Event> events) {
    /**
     * An event marker.
     *
     * @param name the marker's name in Choreo
     * @param timestamp time since the start of the trajectory, in seconds
     */
    public record Event(String name, double timestamp) {}

    public ChoreoTrajectory {
        if (samples.isEmpty()) {
            throw new IllegalArgumentException("Trajectory " + name + " has no samples; generate it in Choreo");
        }
        samples = List.copyOf(samples);
        events = events.stream()
                .sorted(Comparator.comparingDouble(Event::timestamp))
                .toList();
    }

    /**
     * Loads a trajectory from the deploy directory.
     *
     * @param name the file name without its extension
     * @return the trajectory
     * @throws IOException if the file is missing or is not a generated swerve trajectory
     */
    public static ChoreoTrajectory load(String name) throws IOException {
        return load(Filesystem.getDeployDirectory().toPath().resolve("choreo").resolve(name + ".traj"), name);
    }

    static ChoreoTrajectory load(Path file, String name) throws IOException {
        String json = Files.readString(file);
        try {
            return parse(name, json);
        } catch (RuntimeException e) {
            throw new IOException("Could not read trajectory " + file, e);
        }
    }

    private static ChoreoTrajectory parse(String name, String json) {
        Map<?, ?> root = (Map<?, ?>) Jsonb.instance().type(Object.class).fromJson(json);
        Map<?, ?> trajectory = (Map<?, ?>) root.get("trajectory");
        if (!"Swerve".equals(trajectory.get("sampleType"))) {
            throw new IllegalArgumentException("not a swerve trajectory");
        }

        List<SwerveSample> samples = ((List<?>) trajectory.get("samples"))
                .stream()
                        .map(o -> (Map<?, ?>) o)
                        .map(s -> new SwerveSample(
                                number(s, "t"),
                                number(s, "x"),
                                number(s, "y"),
                                number(s, "heading"),
                                number(s, "vx"),
                                number(s, "vy"),
                                number(s, "omega")))
                        .toList();

        List<Event> events = ((List<?>) root.get("events"))
                .stream()
                        .map(o -> (Map<?, ?>) o)
                        // A marker that was never placed on the path has no time to fire at
                        .filter(e -> ((Map<?, ?>) e.get("from")).get("targetTimestamp") != null)
                        .map(e -> {
                            Map<?, ?> from = (Map<?, ?>) e.get("from");
                            return new Event(
                                    (String) e.get("name"),
                                    number(from, "targetTimestamp") + number((Map<?, ?>) from.get("offset"), "val"));
                        })
                        .toList();
        return new ChoreoTrajectory(name, samples, events);
    }

    private static double number(Map<?, ?> object, String key) {
        return ((Number) object.get(key)).doubleValue();
    }

    /** Returns how long the trajectory takes, in seconds. */
    public double totalTime() {
        return samples.getLast().t();
    }

    /** Returns the pose of every sample. */
    public Pose2d[] poses() {
        return samples.stream().map(SwerveSample::pose).toArray(Pose2d[]::new);
    }

    /**
     * Returns the target at a time, interpolated between samples. Times outside the trajectory give
     * its first or last sample.
     *
     * @param time time since the start of the trajectory, in seconds
     */
    public SwerveSample sampleAt(double time) {
        if (time <= samples.getFirst().t()) {
            return samples.getFirst();
        }
        if (time >= totalTime()) {
            return samples.getLast();
        }
        int low = 0;
        int high = samples.size() - 1;
        while (high - low > 1) {
            int mid = (low + high) >>> 1;
            if (samples.get(mid).t() <= time) {
                low = mid;
            } else {
                high = mid;
            }
        }
        return samples.get(low).interpolate(samples.get(high), time);
    }

    /** Returns the same trajectory on the other side of the same alliance's half. */
    public ChoreoTrajectory mirrored(double fieldWidth) {
        return new ChoreoTrajectory(
                name, samples.stream().map(s -> s.mirrored(fieldWidth)).toList(), events);
    }

    /** Returns the same trajectory for the other alliance (the field is rotationally symmetric). */
    public ChoreoTrajectory flipped(double fieldLength, double fieldWidth) {
        return new ChoreoTrajectory(
                name,
                samples.stream().map(s -> s.flipped(fieldLength, fieldWidth)).toList(),
                events);
    }
}
