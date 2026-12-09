package org.firstinspires.ftc.teamcode.OpModes.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Modules.Drive.Drive;
import org.firstinspires.ftc.teamcode.Modules.Hardware;

@TeleOp(name = "Drive DTP Test", group = "Test")
public class DriveTest extends OpMode {
    private Drive drive;
    private Hardware hardware;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hardware = new Hardware(hardwareMap);
        drive = new Drive(hardware, gamepad1);

        telemetry.addLine("INITIALIZE | DPAD-UP = DPD");
        telemetry.update();
    }

    @Override
    public void start() { drive.getHardware().setPose(Hardware.startPose); }

    @Override
    public void loop() {
        drive.update();

        telemetry.addData("START POSE", drive.getHardware().pinpoint.getPosition());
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
}
