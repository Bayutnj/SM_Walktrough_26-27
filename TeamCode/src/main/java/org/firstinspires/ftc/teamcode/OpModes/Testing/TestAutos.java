package org.firstinspires.ftc.teamcode.OpModes.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Modules.Drive.Drive;
import org.firstinspires.ftc.teamcode.Modules.Hardware;

@Autonomous(name = "Test Auto", group = "Test")
public class TestAutos extends LinearOpMode {
    private final Pose2D lineTo = new Pose2D(DistanceUnit.INCH, 24, 40, AngleUnit.DEGREES, 90);

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Hardware hardware = new Hardware(hardwareMap);
        Drive drive = new Drive(hardware, gamepad1);

        waitForStart();
        drive.getHardware().setPose(Hardware.startPose);

        boolean done = false;
        while (opModeIsActive() && !done) {
            done = drive.autoToPoint(lineTo, 2.0);

            telemetry.addData("DONE", done);
            telemetry.addData("MODE", drive.getCurrentState());
            telemetry.addData("DTP MODE", drive.getDriveToPoint().getDrivePhase());
            telemetry.addData("ERROR X & Y DTP", drive.getDriveToPoint().getDerror());
            telemetry.addData("ERROR H DTP", drive.getDriveToPoint().getHerror());
            telemetry.addLine();
            telemetry.addData("CURR X | (INCH)", drive.getCurrentX());
            telemetry.addData("CURR Y | (INCH)", drive.getCurrentY());
            telemetry.addData("CURR H | (DEGREE)", Math.toDegrees(drive.getCurrentHeading()));
            telemetry.addData("CURR X | (VEL)", drive.getXVel());
            telemetry.addData("CURR Y | (VEL)", drive.getYVel());
            telemetry.addData("CURR H | (VEL)", drive.getHeadingVel());
            telemetry.addLine();
            telemetry.addData("DTP LEFT | (POWER)", drive.getDriveToPoint().getLeftPower());
            telemetry.addData("DTP RIGHT | (POWER)", drive.getDriveToPoint().getRightPower());
            telemetry.addData("MOVEMENT LEFT | (POWER)", drive.getHardware().leftMotor.getPower());
            telemetry.addData("MOVEMENT RIGHT | (POWER)", drive.getHardware().rightMotor.getPower());
            telemetry.addData("CURRENT VOLT", drive.getDriveToPoint().getVoltageCompensation().getVoltage());
            telemetry.update();
        }

        drive.getDriveToPoint().stop();
    }
}