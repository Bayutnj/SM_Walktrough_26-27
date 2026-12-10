package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Modules.Drive.Drive;
import org.firstinspires.ftc.teamcode.Modules.Hardware;
import org.firstinspires.ftc.teamcode.Modules.Intake.Intake;
import org.firstinspires.ftc.teamcode.Modules.Shooter.underShooter;

public class Sigmantum {
    public Sigmantum(HardwareMap map, Gamepad gamepad) {
        Hardware hardware = new Hardware(map);
        drive = new Drive(hardware, gamepad);
        intake = new Intake(hardware);
        shooter = new underShooter(hardware, gamepad);
    }
    public Drive drive;
    public Intake intake;
    public underShooter shooter;

    public void Fact() {
        drive.update();
    }

    public void updateTele() { }
    public void DBTele(Telemetry telemetry) {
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
