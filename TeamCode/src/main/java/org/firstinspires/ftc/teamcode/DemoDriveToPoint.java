package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Modules.Drive.Drive;

/**
 * Example autonomous OpMode demonstrating the Drive module:
 *   1. Drive to Point with Pinpoint odometry
 *   2. Motion profiling (acceleration / cruise / deceleration)
 *   3. PID drivetrain (heading + distance control)
 *
 * Hardware config names expected (from Hardware.java):
 *   "lM"  -> left motor (DcMotorEx)
 *   "rM"  -> right motor (DcMotorEx)
 *   "PP"  -> GoBildaPinpointDriver
 *
 * Update the drive coordinates below to match your field.
 */
@Autonomous(name = "Demo: Drive To Point", group = "Drive")
@Disabled
public class DemoDriveToPoint extends LinearOpMode {

    private Drive drive;

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new Drive(hardwareMap, gamepad1);

        // Optional: set the starting pose to match where the robot is placed on the field.
        // drive.getHardware() is not exposed, so set pose via the Pinpoint driver directly if needed.

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ------------------------------------------------------------------
        // Example sequence: drive forward 36 inches, then to a point, then turn.
        // ------------------------------------------------------------------

        // Move 1: drive forward 36 inches from starting pose (0, 0), end facing 0 rad
        telemetry.addData("Status", "Move 1: drive to (36, 0)");
        telemetry.update();
        drive.driveToPoint(36.0, 0.0, 0.0);
        waitUntilDriveFinished();

        // Move 2: drive to (36, 36) and end facing 90 degrees (pi/2)
        telemetry.addData("Status", "Move 2: drive to (36, 36), heading 90 deg");
        telemetry.update();
        drive.driveToPoint(36.0, 36.0, Math.PI / 2.0);
        waitUntilDriveFinished();

        // Move 3: return to origin using a Pose2D, end facing 0
        telemetry.addData("Status", "Move 3: return to (0, 0)");
        telemetry.update();
        drive.driveToPoint(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0));
        waitUntilDriveFinished();

        telemetry.addData("Status", "All moves complete");
        telemetry.update();

        // Keep running so driver station doesn't complain; stop when stop is pressed.
        while (opModeIsActive() && !isStopRequested()) {
            drive.update(); // keep odometry fresh
            telemetry.addData("Pose X", "%.2f in", drive.getPose().getX(DistanceUnit.INCH));
            telemetry.addData("Pose Y", "%.2f in", drive.getPose().getY(DistanceUnit.INCH));
            telemetry.addData("Heading", "%.2f deg", Math.toDegrees(drive.getPose().getHeading(AngleUnit.RADIANS)));
            telemetry.update();
            idle();
        }
    }

    /** Block until the current drive-to-point move completes. */
    private void waitUntilDriveFinished() throws InterruptedException {
        while (opModeIsActive() && !isStopRequested() && !drive.isFinished()) {
            drive.update();
            telemetry.addData("Drive", "Busy: %b", drive.isBusy());
            telemetry.addData("Pose X", "%.2f", drive.getPose().getX(DistanceUnit.INCH));
            telemetry.addData("Pose Y", "%.2f", drive.getPose().getY(DistanceUnit.INCH));
            telemetry.update();
            idle();
        }
        drive.stop();
    }
}
