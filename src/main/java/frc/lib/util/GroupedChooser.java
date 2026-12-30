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

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Consumer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * A dashboard chooser whose options are sorted into groups. It first lists the groups. Choosing one
 * lists its options instead, along with ".." to go back.
 *
 * <p>Going into or out of a group deselects the previous option. The boolean {@code <key>IsOk} on
 * the dashboard is true only while an option is selected.
 */
public class GroupedChooser<V> {
    static final String BACK = "..";
    static final String NOTHING = "No Value Selected";

    private final String key;
    private final Map<String, Map<String, V>> groups = new LinkedHashMap<>();
    private final Selectable<Runnable> chooser = new Selectable<>();
    private final Consumer<V> onChange;

    /**
     * Creates the chooser and publishes it.
     *
     * @param key the chooser's name on the dashboard
     * @param onChange called with the newly selected option, or null when it is deselected
     */
    public GroupedChooser(String key, Consumer<V> onChange) {
        this.key = key;
        this.onChange = onChange;
        chooser.onChange((name, action) -> action.run());
        showGroups();
        Tunables.publish(key, chooser);
        Telemetry.log(key + "IsOk", false);
    }

    /** Adds an option to a group, creating the group if needed. */
    public void add(String group, String name, V option) {
        groups.computeIfAbsent(group, g -> new LinkedHashMap<>()).put(name, option);
        showGroups();
    }

    private void showGroups() {
        Map<String, Runnable> entries = new LinkedHashMap<>();
        groups.keySet()
                .forEach(group -> entries.put(group, () -> {
                    select(null);
                    showGroup(group);
                }));
        show(entries);
    }

    private void showGroup(String group) {
        Map<String, Runnable> entries = new LinkedHashMap<>();
        entries.put(BACK, () -> {
            select(null);
            showGroups();
        });
        groups.get(group).forEach((name, option) -> entries.put(name, () -> select(option)));
        show(entries);
    }

    private void show(Map<String, Runnable> entries) {
        chooser.clear();
        // Also stands in for a choice left over from the previous list
        chooser.addDefault(NOTHING, () -> select(null));
        entries.forEach(chooser::add);
    }

    private void select(V option) {
        Telemetry.log(key + "IsOk", option != null);
        onChange.accept(option);
    }
}
