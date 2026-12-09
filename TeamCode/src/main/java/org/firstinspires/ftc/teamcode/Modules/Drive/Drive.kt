package org.firstinspires.ftc.teamcode.Modules.Drive

import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit
import org.firstinspires.ftc.teamcode.Modules.Hardware
import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import kotlin.math.atan2
import kotlin.math.abs

class Drive(val hardware: Hardware, val gamepad: Gamepad) {
    enum class driveState { MANUAL, DTP }
    val DriveToPoint = DriveToPoint()

    var currentX: Double = 0.0
    var currentY: Double = 0.0;
    var currentHeading: Double = 0.0;
    var xVel: Double = 0.0
    var yVel: Double = 0.0
    var headingVel: Double = 0.0
    var targetPosition: Pose2D = Pose2D(DistanceUnit.INCH, 0.0, 0.0, AngleUnit.RADIANS, Math.toRadians(90.0))
    var currentState = driveState.MANUAL; private set

    private val faceTurnGain = 0.04

    fun update() {
        updateOdo()
        drawFieldOverlay()

       if (gamepad.dpad_up) {
           currentState = driveState.DTP
           val done = DriveToPoint.DriveToPoint(getPosition(), targetPosition, 0.0)
           if (done) {
               DriveToPoint.stop()
               currentState = driveState.MANUAL
           } else {
               hardware.leftMotor.power = DriveToPoint.leftPower
               hardware.rightMotor.power = DriveToPoint.rightPower
           }
       } else {
           if (currentState == driveState.DTP) DriveToPoint.stop()
           currentState = driveState.MANUAL
           movement()
       }
    }

    fun movement() {
        fun format(x: Float) : Double {  return x.toDouble()  }
        val x  = -gamepad.left_stick_y
        val y = gamepad.right_stick_x

        hardware.leftMotor.power = format(x + y).coerceIn(-1.0, 1.0)
        hardware.rightMotor.power = format(x - y).coerceIn(-1.0, 1.0)
    }

    fun updateOdo() {
        hardware.pinpoint.update()
        currentX = hardware.pinpoint.getPosX(DistanceUnit.INCH)
        currentY = hardware.pinpoint.getPosY(DistanceUnit.INCH)
        currentHeading = hardware.pinpoint.getHeading(AngleUnit.RADIANS)
        xVel = hardware.pinpoint.getVelX(DistanceUnit.INCH)
        yVel = hardware.pinpoint.getVelY(DistanceUnit.INCH)
        headingVel = hardware.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS)
    }

    fun drawFieldOverlay() {
        val packet = TelemetryPacket()
        val field = packet.fieldOverlay()
        val pose = hardware.pinpoint.getPosition()

        field.setStrokeWidth(3)
        field.fillCircle(
            pose.getX(DistanceUnit.INCH),
            pose.getY(DistanceUnit.INCH),
            3.0
        )

        val headingRad = pose.getHeading(AngleUnit.RADIANS)
        val arrowLen = 6.0
        field.strokeLine(
            pose.getX(DistanceUnit.INCH),
            pose.getY(DistanceUnit.INCH),
            pose.getX(DistanceUnit.INCH) + arrowLen * Math.cos(headingRad),
            pose.getY(DistanceUnit.INCH) + arrowLen * Math.sin(headingRad)
        )

        field.setStrokeWidth(1)
        field.strokeCircle(
            targetPosition.getX(DistanceUnit.INCH),
            targetPosition.getY(DistanceUnit.INCH),
            4.0
        )

        FtcDashboard.getInstance().sendTelemetryPacket(packet)
    }

    fun faceTarget(target: Pose2D): Boolean {
        val dx = target.getX(DistanceUnit.INCH) - currentX
        val dy = target.getY(DistanceUnit.INCH) - currentY
        val angleToTarget = DriveToPoint.wrap(atan2(dy, dx) - currentHeading)

        val turnPower = (angleToTarget * faceTurnGain).coerceIn(-1.0, 1.0)
        hardware.leftMotor.power = turnPower
        hardware.rightMotor.power = -turnPower

        return abs(angleToTarget) < PARAMS.headingTolerance
    }

    fun getPosition() = Pose2D(DistanceUnit.INCH, currentX, currentY, AngleUnit.RADIANS, currentHeading)

    fun autoToPoint(targetPose: Pose2D, holdTime: Double): Boolean {
        updateOdo()
        val done = DriveToPoint.DriveToPoint(getPosition(), targetPose, holdTime)
        hardware.leftMotor.power = DriveToPoint.leftPower
        hardware.rightMotor.power = DriveToPoint.rightPower
        return done
    }
}
