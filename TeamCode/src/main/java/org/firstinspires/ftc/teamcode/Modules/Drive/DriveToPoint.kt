package org.firstinspires.ftc.teamcode.Modules.Drive

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.teamcode.Control.Controller
import org.firstinspires.ftc.teamcode.Control.VoltageCompensation
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sign

@Config
class PARAMS {
    companion object {
        //            X & Y PID
        @JvmField
        var kP: Double = .035

        @JvmField
        var kI: Double = 0.0

        @JvmField
        var kD: Double = 0.000005

        //            H PID
        @JvmField
        var hP: Double = 0.25

        @JvmField
        var hI: Double = 0.0

        @JvmField
        var hD: Double = 0.0

        @JvmField
        var accel: Double = 0.8

        //            CONSTANTS VARIABLE
        @JvmField
        var driveTolerance: Double = 2.0 // Inch

        @JvmField
        var headingTolerance: Double = Math.toRadians(3.0) // 3º

        @JvmField
        var maxPower = 1.0
    }
}
class DriveToPoint {
    enum class DriveState { AT_TARGET, ON_THE_WAY, IDLE }


    private val drivePID = Controller.pid(PARAMS.kP, PARAMS.kI, PARAMS.kD)
    private val headingPID = Controller.pid(PARAMS.hP, PARAMS.hI, PARAMS.hD)
    val VoltageCompensation = VoltageCompensation()

    var leftPower = 0.0; private set
    var rightPower = 0.0; private set
    var fwd = 0.0
    private var arrived = false
    private var holding = false
    var drivePhase = DriveState.IDLE; private set
    private val loopTimer = ElapsedTime()
    private val holdTimer = ElapsedTime()
    var derror: Double = 0.0
    var herror: Double = 0.0

    fun DriveToPoint(currentPosition: Pose2D, targetPosition: Pose2D, holdTime: Double): Boolean {
        val dt = loopTimer.seconds().coerceIn(0.001, 0.1)
        loopTimer.reset()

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
            val angleToTarget = atan2(dY, dX)
            derror = wrap(angleToTarget - h)

            var dir = 1.0
            if (abs(derror) > PI / 2) {
                dir = -1.0
                derror = wrap(derror - PI * sign(derror))
            }

            fwdcmd = dir * drivePID.calculate(dist, 0.0) * cos(derror)
            turncmd = headingPID.calculate(derror, 0.0)
            holding = false
            drivePhase = DriveState.ON_THE_WAY
        } else {
            herror = wrap(hT - h)
            turncmd = headingPID.calculate(herror, 0.0)
            if (abs(herror) < PARAMS.headingTolerance) {
                if (!holding){ holding = true
                    holdTimer.reset()}
                drivePhase = DriveState.AT_TARGET // finish
                setPower(0.0, 0.0) // Stop
                return holdTimer.seconds() >= holdTime
            }

            holding = false
            drivePhase = DriveState.ON_THE_WAY
        }
        fwd = if (abs(fwdcmd) > abs(fwd))
            fwd + (fwdcmd - fwd).coerceIn(-PARAMS.accel * dt, PARAMS.accel * dt)
        else fwdcmd

        setPower(fwd, turncmd)

        return false
    }

    fun setPower(fwd: Double, turn: Double) {
        val l = fwd + turn
        val r = fwd - turn
        leftPower = VoltageCompensation.calculate(l.coerceIn(-PARAMS.maxPower, PARAMS.maxPower))
        rightPower = VoltageCompensation.calculate(r.coerceIn(-PARAMS.maxPower, PARAMS.maxPower))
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