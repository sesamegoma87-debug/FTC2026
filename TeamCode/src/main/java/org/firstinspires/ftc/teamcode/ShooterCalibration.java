package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "ShooterCalibration", group = "Test")
public class ShooterCalibration extends OpMode {
    private Shooter shooter;
    private DcMotor intakeMotor;
    private Servo supportServo;

    private double targetRpm = 0;

    // ボタン押下状態保持
    private boolean prevA = false;
    private boolean prevY = false;
    private boolean prevX = false;
    private boolean prevB = false; // ★ Bボタン用追加

    // キャリブレーション設定
    private static final double MIN_RPM = 300.0;
    private static final double MAX_RPM = 1500.0;
    private static final double STEP_RPM = 200.0;

    // サーボ位置設定 (0.0〜1.0)
    private static final double SUPPORT_POS = 0.8;

    // ★ サーボ方向制御フラグ (true=REVERSE, false=FORWARD)
    private boolean isSupportReversed = true; // 初期値はREVERSE

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);

        // Intakeモーター初期化
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setPower(0);

        // サポートサーボ初期化
        supportServo = hardwareMap.get(Servo.class, "support_motor");
        updateSupportDirection(); // 初期方向を設定
        supportServo.setPosition(SUPPORT_POS);

        telemetry.addData("状態", "準備OK！ ▶(再生ボタン)を押してください");
        telemetry.addData("目標RPM", "%.0f RPM", targetRpm);
        telemetry.addData("Support Dir", isSupportReversed ? "REVERSE" : "FORWARD");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Aボタン: +200RPM
        boolean a = gamepad1.a;
        if (a && !prevA) {
            if (targetRpm == 0) {
                targetRpm = MIN_RPM;
            } else {
                targetRpm += STEP_RPM;
                if (targetRpm > MAX_RPM) targetRpm = MAX_RPM;
            }
        }
        prevA = a;

        // Yボタン: -200RPM
        boolean y = gamepad1.y;
        if (y && !prevY) {
            targetRpm -= STEP_RPM;
            if (targetRpm < MIN_RPM) targetRpm = 0;
        }
        prevY = y;

        // Xボタン: 即時停止
        boolean x = gamepad1.x;
        if (x && !prevX) {
            targetRpm = 0;
        }
        prevX = x;

        // ★ Bボタン: サポートサーボの方向切替 (REVERSE ↔ FORWARD)
        boolean b = gamepad1.b;
        if (b && !prevB) {
            isSupportReversed = !isSupportReversed;
            updateSupportDirection();
        }
        prevB = b;

        // PID制御更新
        shooter.setTargetRpm(targetRpm);
        shooter.update();

        // Intake連動
        if (targetRpm > 0) {
            intakeMotor.setPower(1.0);
        } else {
            intakeMotor.setPower(0);
        }

        // サポートサーボは常に抑え込み位置を維持
        supportServo.setPosition(SUPPORT_POS);

        // テレメトリ表示
        telemetry.addData("状態", targetRpm > 0 ? "回転中(IntakeON)" : "停止中(IntakeOFF)");
        telemetry.addData("目標RPM", "%.0f RPM", targetRpm);
        telemetry.addData("現在RPM", "%.0f RPM", shooter.getCurrentRpm());
        telemetry.addData("操作", "A:+200 / Y:-200 / X:停止 / B:Support反転");
        telemetry.addData("Support Dir", isSupportReversed ? "REVERSE" : "FORWARD");
        telemetry.update();
    }

    /** サポートサーボの方向を更新するヘルパー */
    private void updateSupportDirection() {
        if (isSupportReversed) {
            supportServo.setDirection(Servo.Direction.REVERSE);
        } else {
            supportServo.setDirection(Servo.Direction.FORWARD);
        }
    }
}