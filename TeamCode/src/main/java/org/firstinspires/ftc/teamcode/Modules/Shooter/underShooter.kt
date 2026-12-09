package org.firstinspires.ftc.teamcode.Modules.Shooter

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.Modules.Hardware

@Config
object shooterPARAMS {
    @JvmField var targetVel: Double = 1200.0

}
class underShooter(hardware: Hardware, val gamepad: Gamepad) {
    val Hardware = hardware

    fun update() {

    }

}