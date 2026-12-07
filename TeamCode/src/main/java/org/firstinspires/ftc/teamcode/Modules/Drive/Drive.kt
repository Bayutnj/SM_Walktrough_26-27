package org.firstinspires.ftc.teamcode.Modules.Drive

import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit
import org.firstinspires.ftc.teamcode.Modules.Hardware

class Drive(hardwareMap: HardwareMap, val gamepad: Gamepad) {
    enum class driveState { MANUAL, DTP }
    val hardware = Hardware(hardwareMap)
    val DriveToPoint = DriveToPoint()

    private var currentX: Double = 0.0
    private var currentY: Double = 0.0;
    private var currentHeading: Double = 0.0;
    private var xVel: Double = 0.0
    private var yVel: Double = 0.0
    private var headingVel: Double = 0.0
    val targetPosition: Pose2D = Pose2D(DistanceUnit.INCH, 12.0, 24.0, AngleUnit.RADIANS, 90.0)
    var currentState = driveState.MANUAL

    fun update() {

       if (gamepad.dpad_up) {
           currentState = driveState.DTP
           DriveToPoint.DriveToPoint(hardware.pinpoint.position, targetPosition, 2.0)
           hardware.leftMotor.power = DriveToPoint.leftPower
           hardware.rightMotor.power = DriveToPoint.rightPower

           if (gamepad.dpad_down) {  DriveToPoint.stop()  }
       } else {
           if (currentState.equals(driveState.DTP)) DriveToPoint.stop()
           currentState = driveState.MANUAL
           movement()
       }

        updateOdo()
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
}
