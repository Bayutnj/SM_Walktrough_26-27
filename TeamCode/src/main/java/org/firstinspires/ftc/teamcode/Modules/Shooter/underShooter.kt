package org.firstinspires.ftc.teamcode.Modules.Shooter

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.teamcode.Control.Controller
import org.firstinspires.ftc.teamcode.Control.VoltageCompensation
import org.firstinspires.ftc.teamcode.Modules.Hardware

@Config
object shooterPARAMS {
    @JvmField var targetVel: Double = 1200.0
    @JvmField var tolerance: Double = 50.0
    @JvmField var maxPower: Double = 1.0
}

class underShooter(val hardware: Hardware, val gamepad: Gamepad) {
    val BangBang = Controller.bangBang()
    val VoltageComp = VoltageCompensation()

    fun shot() {
        val current = getVel()
        val error = shooterPARAMS.targetVel - current
        val bang = BangBang.atTarget(error, shooterPARAMS.tolerance)

        val power = if (!bang) shooterPARAMS.maxPower else 0.0
        val compensate = VoltageComp.calculate(power)
        hardware.underShooter?.power = compensate
    }

    fun stop() {
        hardware.underShooter?.power = 0.0
    }

    fun getVel(): Double {
        return hardware.underShooter?.getVelocity() ?: 0.0
    }
}
