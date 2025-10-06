package org.sert2521.reefscape2025.commands.auto_cycle

import edu.wpi.first.math.geometry.Pose2d
import org.sert2521.reefscape2025.VisionTargetPositions

class AutoCycleTarget(
    name: String,
    location: Pose2d,
    armGoalMeters: Double,
    inOutState: Int // -1 for intake, 0 for nothing, 1 for outtake
) {}

val targetArray: Array<AutoCycleTarget> = arrayOf(
    AutoCycleTarget(
        "ReefR1",
        Pose2d(VisionTargetPositions.reefPositionsRight[0]),
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR2",
        Pose2d(VisionTargetPositions.reefPositionsRight[0]),
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR3",
        Pose2d(VisionTargetPositions.reefPositionsRight[0]),
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR4",
        Pose2d(VisionTargetPositions.reefPositionsRight[0]),
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR5",
        Pose2d(VisionTargetPositions.reefPositionsRight[0]),
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR6",
        Pose2d(VisionTargetPositions.reefPositionsRight[0]),
        0.0,
        1
    ),

    )