# Skip-5.16-Perry
[![CI](https://github.com/WHS-FRC-3467/Skip-5.16/actions/workflows/build.yml/badge.svg)](https://github.com/WHS-FRC-3467/Skip-5.16/actions/workflows/build.yml)

Codebase for the 2026 season REBUILT, second robot Perry

## WPILib 2027 beta branch

This branch (`wpilib-2027.1-beta-port`) is a **test port** of Perry to WPILib 2027.1 beta 1, built on the
`wpilib-2027.1-beta-port` branch of [W8-Library](https://github.com/WHS-FRC-3467/W8-Library). It needs a
Systemcore, and has only been run in simulation.

- **Building**: needs JDK 25. `./gradlew build`, `./gradlew test`, and `./gradlew run` for simulation.
- **Structure**: mechanisms are Commands v3 `Mechanism`s built from `frc.lib.actuators`, swerve is `frc.lib.swerve`,
  the pose is in `GlobalPoseEstimator`, and aiming (the old `RobotState`) is in `Targeting`.
- **Autos**: ChoreoLib has no release for this WPILib yet, so `frc.lib.choreo` reads the `.traj` files itself.
  Choreo's Java code generation is turned off in `NeutralZoneAuto.chor` because it generates code for the old WPILib.
- **Vision**: uses PhotonVision through the W8 library instead of the C2 submodule.
- **event_bob**: its changes are ported too. Its `WPI_C16782.traj` has unresolved merge conflicts, so `dev`'s copy is used.
- **Dashboard**: 2027 publishes under `/Tunables` and `/Telemetry` instead of `/SmartDashboard`, so `elastic.json` was updated to match.
- **Not ported**: SysId, object detection, and the WPI autos, which `event_bob` removed.
