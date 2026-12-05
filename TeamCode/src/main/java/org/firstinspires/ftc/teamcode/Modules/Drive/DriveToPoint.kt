package org.firstinspires.ftc.teamcode.Modules.Drive

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D

class DriveToPoint {
    enum class DriveState { AT_TARGET, ON_THE_WAY, READY, IDLE }
    enum class Direction { X, Y, H }

    class PARAMS {
        companion object {
            @JvmField
            var kP: Double = 0.0
            @JvmField
            var kI: Double = 0.0
            @JvmField
            var kD: Double = 0.0
            @JvmField
            var kV: Double = 0.0
            @JvmField
            var kA: Double = 0.0
            @JvmField
            var kS: Double = 0.0

            @JvmField
            var driveTolerance: Double = 1.0 // Inch
            @JvmField
            var headingTolerance: Double = Math.toRadians(3.0)

            @JvmField
            var maxPower = 1.0
        }
    }

    var drivePhase = DriveState.IDLE; private set

    fun DriveToPoint(currentPosition: Pose2D, targetPosition: Pose2D, holdTime: Double): Boolean {
        return true
    }
}