package org.firstinspires.ftc.teamcode.Modules.Drive

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.teamcode.Control.Controller
import kotlin.math.hypot

class DriveToPoint {
    enum class DriveState { AT_TARGET, ON_THE_WAY, READY, IDLE }
    enum class Direction { X, Y, H }

    class PARAMS {
        companion object {
            //            X & Y PID
            @JvmField
            var kP: Double = 0.0

            @JvmField
            var kI: Double = 0.0

            @JvmField
            var kD: Double = 0.0

            //            H PID
            @JvmField
            var hP: Double = 0.0

            @JvmField
            var hI: Double = 0.0

            @JvmField
            var hD: Double = 0.0

            //            Static Fraction
            @JvmField
            var kV: Double = 0.0

            @JvmField
            var kA: Double = 0.0

            @JvmField
            var kS: Double = 0.0

            @JvmField
            var accel: Double = 0.005

//            CONSTANTS VARIABLE
            @JvmField
            var driveTolerance: Double = 1.0 // Inch

            @JvmField
            var headingTolerance: Double = Math.toRadians(3.0)

            @JvmField
            var maxPower = 1.0
        }
    }

    private val drivePID = Controller.pid(PARAMS.kP, PARAMS.kI, PARAMS.kD)
    private val driveProfile = Controller.feedforward(PARAMS.kV, PARAMS.kS, PARAMS.kA)

    var leftPower = 0.0; private set
    var rightPower = 0.0; private set

    var drivePhase = DriveState.IDLE; private set
    var robotDirection = Direction.X; private set// X = forward, Y = strafe, H = heading

    fun DriveToPoint(currentPosition: Pose2D, targetPosition: Pose2D, holdTime: Double): Boolean {
        val x = currentPosition.getX(DistanceUnit.INCH)
        val y = currentPosition.getY(DistanceUnit.INCH)
        val h = currentPosition.getHeading(AngleUnit.RADIANS)

        val xT = targetPosition.getX(DistanceUnit.INCH)
        val yT = targetPosition.getY(DistanceUnit.INCH)
        val hT = targetPosition.getHeading(AngleUnit.RADIANS)

        drivePID.setGains(PARAMS.kP, PARAMS.kI, PARAMS.kD)

        val dX = xT - x
        val dY = yT - y
        hypot(dX,dY) // distance

        return true
    }

    fun stop() {

    }
}