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

    fun update() {

        movement()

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
