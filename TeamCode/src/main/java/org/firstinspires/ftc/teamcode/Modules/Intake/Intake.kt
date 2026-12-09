package org.firstinspires.ftc.teamcode.Modules.Intake

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.Modules.Hardware
@Config
object IntakePARAMS {
    @JvmField var maxPower = 1.0
}
class Intake(hardware: Hardware) {
    private val Hardware = hardware
    enum class intakeState { FORWARD, REVERSE, OFF }
    var currentState = intakeState.FORWARD; private set

    fun setFwd() {
        currentState = intakeState.FORWARD
        Hardware.intake.power = IntakePARAMS.maxPower
    }
    fun setRvs() {
        currentState = intakeState.REVERSE
        Hardware.intake.power = -IntakePARAMS.maxPower
    }
    fun stop() {
        currentState = intakeState.OFF
        Hardware.intake.power  = 0.0
    }
    fun macros() {
      when(currentState) {
          intakeState.FORWARD -> setRvs()
          intakeState.REVERSE -> stop()
          intakeState.OFF -> setFwd()
        }
    }
}