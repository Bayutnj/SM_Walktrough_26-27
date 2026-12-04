package org.firstinspires.ftc.teamcode.Control;

/**
 * A trapezoidal (S-curve-free) motion profile.
 *
 * Given a start position, target position, max velocity, max acceleration, and
 * max deceleration, it generates a velocity profile that:
 *   1. Accelerates at maxAccel up to maxVel (or until it must start braking)
 *   2. Cruises at maxVel (if there's enough distance)
 *   3. Decelerates at maxDecel so it arrives exactly at the target with zero velocity
 *
 * If the distance is too short to reach maxVel, it produces a triangular profile
 * with a lower peak velocity.
 *
 * Usage:
 *     MotionProfile profile = new MotionProfile(0, 60, 24, 60, 60); // inches, in/s, in/s^2
 *     while (!finished) {
 *         MotionProfile.State s = profile.getState(elapsedSeconds);
 *         double power = s.velocity / 24.0; // normalize to [-1, 1]
 *         // apply power ...
 *     }
 */
public class MotionProfile {

    /** Result of querying the profile at a point in time. */
    public static class State {
        public final double position; // position along the profile (same units as start/target)
        public final double velocity; // velocity at this point in time (units/sec)
        public final boolean finished;// true once the profile has completed

        public State(double position, double velocity, boolean finished) {
            this.position = position;
            this.velocity = velocity;
            this.finished = finished;
        }
    }

    private final double startPos;
    private final double targetPos;
    private final double maxVel;
    private final double maxAccel;
    private final double maxDecel;
    private final double totalDistance; // signed: target - start

    // Phase durations (seconds)
    private double tAccel = 0;
    private double tCruise = 0;
    private double tDecel = 0;
    private double tTotal = 0;
    private double vCruise = 0; // peak velocity reached (signed)

    public MotionProfile(double startPos, double targetPos,
                         double maxVel, double maxAccel, double maxDecel) {
        this.startPos = startPos;
        this.targetPos = targetPos;
        this.maxVel = Math.abs(maxVel);
        this.maxAccel = Math.abs(maxAccel);
        this.maxDecel = Math.abs(maxDecel);
        this.totalDistance = targetPos - startPos;
        computePhases();
    }

    private void computePhases() {
        double distance = Math.abs(totalDistance);
        int dir = (totalDistance >= 0) ? 1 : -1;

        // Time and distance to accelerate to maxVel, and to decelerate from maxVel
        double tAccelToMax = maxVel / maxAccel;
        double tDecelFromMax = maxVel / maxDecel;
        double distAccel = 0.5 * maxAccel * tAccelToMax * tAccelToMax;
        double distDecel = 0.5 * maxDecel * tDecelFromMax * tDecelFromMax;

        if (distAccel + distDecel < distance) {
            // Enough room for a full trapezoid: accel -> cruise -> decel
            tAccel = tAccelToMax;
            tDecel = tDecelFromMax;
            double distCruise = distance - distAccel - distDecel;
            tCruise = distCruise / maxVel;
            vCruise = dir * maxVel;
        } else {
            // Short move: triangular profile, peak velocity < maxVel
            // 0.5 * v^2 / accel + 0.5 * v^2 / decel = distance
            double vPeak = Math.sqrt(2.0 * distance / (1.0 / maxAccel + 1.0 / maxDecel));
            tAccel = vPeak / maxAccel;
            tDecel = vPeak / maxDecel;
            tCruise = 0.0;
            vCruise = dir * vPeak;
        }

        tTotal = tAccel + tCruise + tDecel;
    }

    /**
     * Get the profile state at the given elapsed time (seconds) since the move started.
     * Clamps elapsed to [0, tTotal] so the profile always ends exactly at the target.
     */
    public State getState(double elapsedSeconds) {
        double t = Math.max(0.0, Math.min(elapsedSeconds, tTotal));
        int dir = (totalDistance >= 0) ? 1 : -1;
        boolean finished = (elapsedSeconds >= tTotal);

        double position;
        double velocity;

        if (t <= tAccel) {
            // Acceleration phase
            velocity = dir * maxAccel * t;
            position = startPos + dir * (0.5 * maxAccel * t * t);
        } else if (t <= tAccel + tCruise) {
            // Cruise phase
            velocity = vCruise;
            double distAccelCruise = 0.5 * maxAccel * tAccel * tAccel;
            position = startPos + dir * (distAccelCruise + vCruise * (t - tAccel));
        } else {
            // Deceleration phase
            double td = t - (tAccel + tCruise);
            velocity = dir * (vCruise - maxDecel * td);
            double distAccelCruise = 0.5 * maxAccel * tAccel * tAccel + vCruise * tCruise;
            position = startPos + dir * (distAccelCruise + vCruise * td - 0.5 * maxDecel * td * td);
        }

        return new State(position, velocity, finished);
    }

    public double getTotalTime() {
        return tTotal;
    }

    public double getTotalDistance() {
        return totalDistance;
    }
}
