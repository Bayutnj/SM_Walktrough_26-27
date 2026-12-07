package org.firstinspires.ftc.teamcode.Modules.Drive

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.teamcode.Control.Controller
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.time.Duration.Companion.seconds

class DriveToPoint {
    enum class DriveState { AT_TARGET, ON_THE_WAY, IDLE }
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
    private val headingPID = Controller.pid(PARAMS.hP, PARAMS.hI, PARAMS.hD)

    var leftPower = 0.0; private set
    var rightPower = 0.0; private set
    var fwd = 0.0
    private var arrived = false
    private var holding = false
    var drivePhase = DriveState.IDLE; private set
    var robotDirection = Direction.X; private set// X = forward, Y = strafe, H = heading

    fun DriveToPoint(currentPosition: Pose2D, targetPosition: Pose2D, holdTime: Double): Boolean {
        drivePID.setGains(PARAMS.kP, PARAMS.kI, PARAMS.kD) // Update DPID
        headingPID.setGains(PARAMS.hP, PARAMS.hI, PARAMS.hD) // Update HPID

        val x = currentPosition.getX(DistanceUnit.INCH)
        val y = currentPosition.getY(DistanceUnit.INCH)
        val h = currentPosition.getHeading(AngleUnit.RADIANS)

        val xT = targetPosition.getX(DistanceUnit.INCH)
        val yT = targetPosition.getY(DistanceUnit.INCH)
        val hT = targetPosition.getHeading(AngleUnit.RADIANS)

        val dX = xT - x
        val dY = yT - y
        val dist = hypot(dX,dY) // distance

        if(dist < PARAMS.driveTolerance) arrived = true
        else if(dist > PARAMS.driveTolerance * 2) arrived = false

        var fwdcmd = 0.0
        var turncmd: Double
        if (!arrived) {
            val derror = wrap(atan2(dY,dX) - h) // wrap the angle of (dy-dx)-h to get robot face dir
            fwdcmd = drivePID.calculate(dist, derror)
            turncmd = headingPID.calculate(derror, 0.0) // No Rotation because no setpoint
            holding = false
            drivePhase = DriveState.ON_THE_WAY
        } else {
            val herror = wrap(hT - h)

            if (abs(herror) < PARAMS.headingTolerance) {

            }
        }

        return true
    }

    fun setPower(fwd: Double, turn: Double) {
        val l = fwd - turn
        val r = fwd + turn
        leftPower = l.coerceIn(-PARAMS.maxPower, PARAMS.maxPower)
        rightPower = r.coerceIn(-PARAMS.maxPower, PARAMS.maxPower)
    }

    fun stop() {
        setPower(0.0, 0.0)
        fwd = 0.0
        arrived = false
        holding = false
        drivePhase = DriveState.IDLE
    }

    fun wrap(a: Double): Double {
        var r = a
        while (r > PI) r -= 2 * PI
        while (r < -PI) r += 2 * PI
        return r
    }
}