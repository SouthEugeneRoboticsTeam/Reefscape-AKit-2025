package org.sert2521.reefscape2025.commands.auto_cycle

import com.pathplanner.lib.path.GoalEndState
import com.pathplanner.lib.path.PathConstraints
import com.pathplanner.lib.path.PathPlannerPath
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import org.sert2521.reefscape2025.VisionTargetPositions


val targetMap: Map<String, Pose2d> = mapOf( //NEED TO MAKE A DIAGRAM OF WHAT IS WHERE
    /**
    ####BARGE###

         R4
      R5/--\R3
      R6\__/R2
         R1
    SL        SR
    ##ALLIANCE##
    **/
    // Reef Left
    "ReefL1" to VisionTargetPositions.reefPositionsLeft[0],
    "ReefL2" to VisionTargetPositions.reefPositionsLeft[1],
    "ReefL3" to VisionTargetPositions.reefPositionsLeft[2],
    "ReefL4" to VisionTargetPositions.reefPositionsLeft[3],
    "ReefL5" to VisionTargetPositions.reefPositionsLeft[4],
    "ReefL6" to VisionTargetPositions.reefPositionsLeft[5],

    // Reef Right
    "ReefR1" to VisionTargetPositions.reefPositionsRight[0],
    "ReefR2" to VisionTargetPositions.reefPositionsRight[1],
    "ReefR3" to VisionTargetPositions.reefPositionsRight[2],
    "ReefR4" to VisionTargetPositions.reefPositionsRight[3],
    "ReefR5" to VisionTargetPositions.reefPositionsRight[4],
    "ReefR6" to VisionTargetPositions.reefPositionsRight[5],

    // Station
    "StationL" to Pose2d(0.0, 0.0, Rotation2d(0.0)),
    "StationR" to Pose2d(0.0, 0.0, Rotation2d(0.0))
)

fun generatePath(startWaypoint: String, endWaypoint: String, endAngle: Rotation2d): PathPlannerPath {
    val waypoints = PathPlannerPath.waypointsFromPoses(
        targetMap[startWaypoint],
        Pose2d(3.0, 1.0, Rotation2d.fromDegrees(0.0)),
        targetMap[endWaypoint]
    )
    val constraints = PathConstraints(3.0, 3.0, 2 * Math.PI, 4 * Math.PI)
    val finalPath = PathPlannerPath(
        waypoints,
        constraints,
        null,  // The ideal starting state, this is only relevant for pre-planned paths, so can be null for on-the-fly paths.
        GoalEndState(
            0.0,
            endAngle
        ) // Goal end state. You can set a holonomic rotation here. If using a differential drivetrain, the rotation will have no effect.
    )
    return finalPath
}