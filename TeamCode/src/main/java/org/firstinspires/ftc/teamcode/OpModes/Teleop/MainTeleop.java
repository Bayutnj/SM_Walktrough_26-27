package org.firstinspires.ftc.teamcode.OpModes.Teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Sigmantum;
import org.firstinspires.ftc.teamcode.Util.Alliance;

import java.util.List;

public class MainTeleop extends OpMode {
    protected Sigmantum sigma;
    protected List<LynxModule> allHubs;
    public void onInit() {}
    public void onStart() {}
    public void onUpdate() {}
    public void setAlliance(Alliance a) {}

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        sigma = new Sigmantum(hardwareMap, gamepad1);
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        onInit();
    }

    @Override
    public void start() {
        onStart();
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        sigma.DBTele(telemetry);

        onUpdate();
    }
}
