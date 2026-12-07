package org.firstinspires.ftc.teamcode.Modules;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class Hardware {
    private HardwareMap map;
    public DcMotorEx leftMotor;
    public DcMotorEx rightMotor;
    public GoBildaPinpointDriver pinpoint;
    public DcMotorEx underShooter;
    public static boolean useVoltageCompensate = true;
    public static VoltageSensor voltageSensor;

    private Pose2D startPose = new Pose2D(DistanceUnit.INCH, 0,0 , AngleUnit.RADIANS, 0);

    public Hardware(HardwareMap map) {
        this.map = map;

        leftMotor = this.map.get(DcMotorEx.class, "lM");
        rightMotor = this.map.get(DcMotorEx.class, "rM");
        leftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        rightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pinpoint = this.map.get(GoBildaPinpointDriver.class, "PP");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setOffsets(0,0, DistanceUnit.MM);
        pinpoint.resetPosAndIMU();
        pinpoint.setPosition(startPose);

//        underShooter = this.map.get(DcMotorEx.class, "undShot");
//        underShooter.setDirection(DcMotorSimple.Direction.FORWARD);
//        underShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        underShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        underShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        voltageSensor = map.voltageSensor.iterator().next();
    }

    public void setPose(Pose2D pose) { this.startPose = pose; }
}
