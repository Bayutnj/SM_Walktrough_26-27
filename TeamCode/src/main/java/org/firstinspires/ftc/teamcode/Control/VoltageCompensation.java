package org.firstinspires.ftc.teamcode.Control;

import org.firstinspires.ftc.teamcode.Modules.Hardware;

public class VoltageCompensation {
    private final double nominalVolt = 13.0;
    public double calculate(double p) {
        if (Hardware.useVoltageCompensate && Hardware.voltageSensor != null) {
            double currentVolt = Hardware.voltageSensor.getVoltage();
            double factor = nominalVolt / currentVolt;
            return Math.max(-1.0, Math.min(1.0, p * factor));
        }
        return p;
    }

    public double getVoltage() {
        if (Hardware.voltageSensor != null) {
            return Hardware.voltageSensor.getVoltage();
        }
        return nominalVolt;
    }
}
