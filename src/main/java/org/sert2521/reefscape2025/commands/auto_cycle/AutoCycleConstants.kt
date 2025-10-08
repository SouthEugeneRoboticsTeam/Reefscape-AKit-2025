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
    // Reef
        // Right
    AutoCycleTarget(
        "ReefR1",
        VisionTargetPositions.reefPositionsRight[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR2",
        VisionTargetPositions.reefPositionsRight[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR3",
        VisionTargetPositions.reefPositionsRight[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR4",
        VisionTargetPositions.reefPositionsRight[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR5",
        VisionTargetPositions.reefPositionsRight[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefR6",
        VisionTargetPositions.reefPositionsRight[0],
        0.0,
        1
    ),
        // Left
    AutoCycleTarget(
        "ReefL1",
        VisionTargetPositions.reefPositionsLeft[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefL2",
        VisionTargetPositions.reefPositionsLeft[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefL3",
        VisionTargetPositions.reefPositionsLeft[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefL4",
        VisionTargetPositions.reefPositionsLeft[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefL5",
        VisionTargetPositions.reefPositionsLeft[0],
        0.0,
        1
    ),
    AutoCycleTarget(
        "ReefL6",
        VisionTargetPositions.reefPositionsLeft[0],
        0.0,
        1
    ),

    )