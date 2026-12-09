package org.firstinspires.ftc.teamcode.Control;

public class Controller {
    public enum Mode { PID, FEEDFORWARD, BANGBANG }

    private Mode mode;
    private double kP, kI, kD;
    private double kV, kS, kA;

    private double integral = 0;
    private double prevError = 0;
    private long lastTime = 0;

    private Controller(Mode mode) { this.mode = mode; }

    public static Controller pid(double kP, double kI, double kD) {
        Controller c = new Controller(Mode.PID);
        c.kP = kP; c.kI = kI; c.kD = kD;
        c.lastTime = System.nanoTime();
        return c;
    }

    public static Controller feedforward(double kV, double kS, double kA) {
        Controller c = new Controller(Mode.FEEDFORWARD);
        c.kV = kV; c.kS = kS; c.kA = kA;
        return c;
    }

    public static Controller bangBang() {
        return new Controller(Mode.BANGBANG);
    }

    public void setGains(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }


    public double calculate(double error, double setpoint) {
        if (mode != Mode.PID) throw new IllegalStateException("Use pid()");
        long now = System.nanoTime();
        double dt = (now - lastTime) / 1_000_000_000.0;
        lastTime = now;
        if (dt <= 0) dt = 0.02;

        integral += error * dt;
        double deriv = (error - prevError) / dt;
        prevError = error;

        return clamp(kP * error + kI * integral + kD * deriv);
    }

    public double calculate(double error, double setpoint, double accel) {
        if (mode != Mode.FEEDFORWARD) throw new IllegalStateException("Use feedforward()");
        return clamp(kV * setpoint + kS * Math.signum(error) + kA * accel);
    }

    public boolean atTarget(double error, double tolerance) {
        if (mode != Mode.BANGBANG) throw new IllegalStateException("Use bangBang()");
        prevError = error;
        return Math.abs(prevError) <= tolerance;
    }

    private double clamp(double v) {
        return Math.max(-1.0, Math.min(1.0, v));
    }

    public void reset() {
        integral = 0;
        prevError = 0;
        lastTime = System.nanoTime();
    }
}
