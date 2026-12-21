package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "ShooterTest", group = "Test")
public class ShooterTeleOp extends OpMode {
    private Shooter shooter;
    private double targetRpm = 0;

    private boolean prevA = false;
    private boolean prevY = false;
    private boolean prevX = false;

    // RPM設定
    private static final double MIN_RPM = 300.0;
    private static final double MAX_RPM = 1500.0;
    private static final double STEP_RPM = 100.0;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        telemetry.addData("状態", "準備OK！ ▶(再生ボタン)を押してください");
        telemetry.addData("目標RPM", "%.0f RPM", targetRpm);
        telemetry.update();
    }

    @Override
    public void loop() {
        // Aボタン: +100RPM
        boolean a = gamepad1.a;
        if (a && !prevA) {
            if (targetRpm == 0) {
                targetRpm = MIN_RPM; // 初回は300RPMから開始
            } else {
                targetRpm += STEP_RPM;
                if (targetRpm > MAX_RPM) targetRpm = MAX_RPM;
            }
        }
        prevA = a;

        // Yボタン: -100RPM
        boolean y = gamepad1.y;
        if (y && !prevY) {
            targetRpm -= STEP_RPM;
            if (targetRpm < MIN_RPM) targetRpm = 0; // 300未満なら停止
        }
        prevY = y;

        // Xボタン: 即時停止
        boolean x = gamepad1.x;
        if (x && !prevX) {
            targetRpm = 0;
        }
        prevX = x;

        shooter.setTargetRpm(targetRpm);
        shooter.update();

        telemetry.addData("状態", targetRpm > 0 ? "回転中" : "停止中");
        telemetry.addData("目標RPM", "%.0f RPM (範囲: %.0f〜%.0f)", targetRpm, MIN_RPM, MAX_RPM);
        telemetry.addData("現在RPM", "%.0f RPM", shooter.getCurrentRpm());
        telemetry.addData("操作", "A:+100 / Y:-100 / X:停止");
        telemetry.update();
    }
}