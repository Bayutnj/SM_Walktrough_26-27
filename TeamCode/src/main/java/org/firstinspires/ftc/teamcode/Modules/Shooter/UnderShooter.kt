package org.firstinspires.ftc.teamcode.Modules.Shooter

import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.Control.Controller
import org.firstinspires.ftc.teamcode.Control.VoltageCompensation
import org.firstinspires.ftc.teamcode.Modules.Hardware

enum class ShootMode { PID, BANGBANG }

class UnderShooter(hardwareMap: HardwareMap, val gamepad: Gamepad) {
    private val hwmap = Hardware(hardwareMap)
    private val pid = Controller.pid(kP, kI, kD)
    private val voltacom = VoltageCompensation()

    companion object {
        @JvmField
        var targetVelocity: Double = 1000.0

        @JvmField
        var kP: Double = 0.02

        @JvmField
        var kI: Double = 0.0

        @JvmField
        var kD: Double = 0.0

        @JvmField
        var bangBangTolerance: Double = 50.0

        @JvmField
        var maxPower: Double = 1.0

        @JvmField
        var mode: ShootMode = ShootMode.PID

//        @JvmField
//        var enabled: Boolean = true
    }

    fun update() {
        if (!gamepad.y) {
            stop()
            return
        }

        val error = targetVelocity - getVelocity()

        val rawPower = when (mode) {
            ShootMode.PID -> {
                pid.setGains(kP, kI, kD)
                pid.calculate(error, targetVelocity)
            }

            ShootMode.BANGBANG -> {
                if (Math.abs(error) > bangBangTolerance) {
                    if (error > 0) 1.0 else 0.0
                } else {
                    0.0
                }
            }
        }.coerceIn(0.0, maxPower)

        hwmap.underShooter.setPower(voltacom.calculate(rawPower))
    }

    fun getVelocity(): Double = hwmap.underShooter.getVelocity()

    fun stop() {
        hwmap.underShooter.setPower(0.0)
        pid.reset()
    }

    fun reset() {
        pid.reset()
    }
}
