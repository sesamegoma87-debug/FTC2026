package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "★タレットTick測定器", group = "Test")
public class TurretCalibrator extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret_motor");
        turret.setPower(0);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // 手で回しやすいように脱力
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("タレットを手で正面(0°)にして START");
        telemetry.update();

        waitForStart();

        int zeroPos = turret.getCurrentPosition();

        while (opModeIsActive()) {
            // Aボタンを押すと現在の位置を 0 にリセット
            if (gamepad1.a) {
                zeroPos = turret.getCurrentPosition();
            }

            int currentTicks = turret.getCurrentPosition() - zeroPos;

            telemetry.addLine("=== タレットTick実測器 ===");
            telemetry.addLine("Aボタン: 現在位置を0にリセット");
            telemetry.addData("現在のRaw Ticks", currentTicks);
            telemetry.addLine("--------------------------------");
            telemetry.addData("もし今 [90°] なら1周Ticks", (int)(currentTicks * 4.0));
            telemetry.addData("もし今 [180°] なら1周Ticks", (int)(currentTicks * 2.0));
            telemetry.addData("もし今 [360°(1周)] なら1周Ticks", currentTicks);
            telemetry.update();
        }
    }
}