package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** collect_motor の単体テスト。RB=回収ON/OFF, LB長押し=逆回転, 十字上下=パワー±0.1 */
@TeleOp(name = "Collect Test", group = "Test")
public class CollectTest extends LinearOpMode {
    private static final double POWER_STEP = 0.1;

    @Override
    public void runOpMode() {
        Collector collector = new Collector(hardwareMap);

        telemetry.addData("状態", "準備OK");
        telemetry.addData("操作", "RB=回収ON/OFF, LB長押し=逆回転, 十字上下=パワー");
        telemetry.update();

        waitForStart();

        boolean collecting = false;
        // INIT中から押したままでも回り出さない
        boolean prevRb = gamepad1.right_bumper;
        boolean prevU = gamepad1.dpad_up, prevD = gamepad1.dpad_down;

        while (opModeIsActive()) {
            boolean rb = gamepad1.right_bumper;
            if (rb && !prevRb) collecting = !collecting;
            prevRb = rb;

            boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down;
            if (u && !prevU) collector.setPower(collector.getPower() + POWER_STEP);
            if (d && !prevD) collector.setPower(collector.getPower() - POWER_STEP);
            prevU = u; prevD = d;

            String state;
            if (gamepad1.left_bumper) {
                collector.reverse();
                state = "逆回転";
            } else if (collecting) {
                collector.start();
                state = "回収中";
            } else {
                collector.stop();
                state = "停止";
            }

            telemetry.addData("状態", state);
            telemetry.addData("パワー設定", "%.1f", collector.getPower());
            telemetry.addData("操作", "RB=回収ON/OFF, LB長押し=逆回転, 十字上下=パワー");
            telemetry.update();
        }

        collector.stop();
    }
}
