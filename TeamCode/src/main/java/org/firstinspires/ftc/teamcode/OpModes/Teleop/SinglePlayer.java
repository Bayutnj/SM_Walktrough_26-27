package org.firstinspires.ftc.teamcode.OpModes.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Util.Alliance;

@TeleOp(name = "Single Player | Farming Aura🤑", group = "Matches")
public class SinglePlayer extends MainTeleop{

    private boolean shooterOn = false;
    private boolean prevY = false;

    @Override
    public void onStart() {
        super.onStart();
    }

    @Override
    public void setAlliance(Alliance a) {}
    @Override
    public void onUpdate() {
        sigma.Fact();

        if (gamepad1.left_bumper) { sigma.intake.macros(); }

        if (gamepad1.y && !prevY) { shooterOn = !shooterOn; }
        prevY = gamepad1.y;
        if (shooterOn) { sigma.shooter.shot(); } else { sigma.shooter.stop(); }
    }
}
