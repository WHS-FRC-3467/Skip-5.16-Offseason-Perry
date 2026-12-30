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

package frc.robot;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;

import frc.lib.util.GroupedChooser;
import frc.robot.commands.autos.AutoCommands;
import frc.robot.commands.autos.AutoUtil;
import frc.robot.commands.autos.BAuto;
import frc.robot.commands.autos.DcmpAuto;
import frc.robot.commands.autos.DcmpAuto.Route;
import frc.robot.commands.autos.FullNeutralAuto;
import frc.robot.commands.autos.StationaryAuto;
import java.io.IOException;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunables;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/** The auto chooser: creates the autos, previews the selected one, and runs it. */
public class AutoHandler {
    @FunctionalInterface
    private interface AutoLoader {
        AutoUtil.Auto load() throws IOException;
    }

    private final GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();
    private final GroupedChooser<AutoUtil.Auto> autoChooser;
    private final Field2d previewField = new Field2d();
    private final Alert loadFailedAlert =
            new Alert("auto_trajectories_missing", "Auto trajectories missing, some autos are unavailable", Level.HIGH);
    private final AutoUtil.AutoCtx autoContext;

    private AutoUtil.Auto selectedAuto = null;
    private Command selectedAutoCommand = null;
    private Command startedAutoCommand = null;
    private List<Pose2d> previewPoses = List.of();
    private Optional<Alliance> lastAlliance = Optional.empty();

    public AutoHandler(AutoUtil.AutoCtx autoContext) {
        this.autoContext = autoContext;
        autoChooser = new GroupedChooser<>("Auto Choices", this::select);
        addAuto("Current", "B-Left", () -> new BAuto(false));
        addAuto("Current", "B-Right", () -> new BAuto(true));
        addAuto("Current", "FullNeutral-Left", FullNeutralAuto::new);
        addAuto("Dcmp", "B-Left", () -> new DcmpAuto(Route.B, false));
        addAuto("Dcmp", "B-Right", () -> new DcmpAuto(Route.B, true));
        addAuto("Dcmp", "C1678Unsafe-Left", () -> new DcmpAuto(Route.C1678_UNSAFE, false));
        addAuto("Dcmp", "C1678Unsafe-Right", () -> new DcmpAuto(Route.C1678_UNSAFE, true));
        addAuto("Dcmp", "C1678Safe-Left", () -> new DcmpAuto(Route.C1678_SAFE, false));
        addAuto("Dcmp", "C1678Safe-Right", () -> new DcmpAuto(Route.C1678_SAFE, true));
        addAuto("Other", "None", StationaryAuto::none);
        addAuto("Other", "Preload", StationaryAuto::preload);
        addAuto("Other", "Wheel Radius Characterization", StationaryAuto::wheelRadiusCharacterization);
        Tunables.publish("Auto Preview", previewField);
        AutoCommands.publishDelays();
    }

    private void addAuto(String group, String name, AutoLoader loader) {
        try {
            autoChooser.add(group, name, loader.load());
        } catch (IOException e) {
            loadFailedAlert.set(true);
            DriverStationErrors.reportError(e.toString(), e.getStackTrace());
        }
    }

    /** Selects an auto, or null for none, and builds its command now so that starting is quick. */
    void select(AutoUtil.Auto auto) {
        selectedAuto = auto;
        selectedAutoCommand = auto == null ? null : auto.create(autoContext);
        updatePreview();
    }

    /** Schedules the auto to run if an auto has been selected */
    public void startAuto() {
        if (selectedAuto != null) {
            List<Pose2d> poses = selectedAuto.getPoses();
            if (!poses.isEmpty()) {
                poseEstimator.resetPose(poses.getFirst());
            }
            startedAutoCommand = selectedAutoCommand;
            Scheduler.getDefault().schedule(startedAutoCommand);
        }
    }

    /** Cancels the auto that was started, even if another one has been selected since */
    public void cancelAuto() {
        if (startedAutoCommand != null) {
            Scheduler.getDefault().cancel(startedAutoCommand);
            startedAutoCommand = null;
        }
    }

    /**
     * Call while disabled to keep the dashboard preview in sync with the current alliance, and to
     * show how well the robot is placed for the selected auto.
     */
    public void prepare() {
        var alliance = MatchState.getAlliance();
        if (!alliance.equals(lastAlliance)) {
            lastAlliance = alliance;
            updatePreview();
        }
        checkStartPose();
    }

    private void updatePreview() {
        previewPoses = selectedAuto == null ? List.of() : selectedAuto.getPoses();
        previewField.getObject("path").setPoses(previewPoses);
        Logger.recordOutput("AutoPreview", previewPoses.toArray(Pose2d[]::new));
    }

    private void checkStartPose() {
        Pose2d robotPose = poseEstimator.getEstimatedPose();
        previewField.setRobotPose(robotPose);

        double inches = -1.0;
        double degrees = -1.0;
        boolean positionOk = false;
        boolean rotationOk = false;
        if (!previewPoses.isEmpty()) {
            Pose2d startPose = previewPoses.getFirst();
            previewField.getObject("startPose").setPose(startPose);
            Logger.recordOutput("Auto/StartPose", startPose);
            Telemetry.log("Start Pose (x, y, degrees)", new double[] {
                startPose.getX(), startPose.getY(), startPose.getRotation().getDegrees()
            });

            inches = metersToRoundedInches(robotPose.getTranslation().getDistance(startPose.getTranslation()));
            degrees = round(Math.abs(
                    robotPose.getRotation().minus(startPose.getRotation()).getDegrees()));
            positionOk = inches < Constants.STARTING_POSE_DRIVE_TOLERANCE.in(Inches);
            rotationOk = degrees < Constants.STARTING_POSE_ROT_TOLERANCE_DEGREES.in(Degrees);
        }
        Telemetry.log("Auto Pose Check/Inches from Start", inches);
        Telemetry.log("Auto Pose Check/Robot Position Within Tolerance", positionOk);
        Telemetry.log("Auto Pose Check/Degrees from Start", degrees);
        Telemetry.log("Auto Pose Check/Robot Rotation Within Tolerance", rotationOk);
    }

    private static double metersToRoundedInches(double meters) {
        return round(meters / 0.0254);
    }

    private static double round(double value) {
        return Math.round(value * 100.0) / 100.0;
    }
}
