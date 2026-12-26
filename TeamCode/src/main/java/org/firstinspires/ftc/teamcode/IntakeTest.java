package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "IntakeTest", group = "Test")
public class IntakeTest extends LinearOpMode {
    private DcMotor intakeMotor;
    private Shooter shooter; // PID制御付きシュータークラスを使用

    private boolean isRunning = false;
    private boolean prevRb = false;

    // シューター目標RPM
    private static final double SHOOTER_TARGET_RPM = 1000.0;

    @Override
    public void runOpMode() throws InterruptedException {
        // --- 1. Intakeモーター初期化 ---
        intakeMotor = hardwareMap.dcMotor.get("intake_motor");
        // ★ 吸い込み方向を REVERSE に設定
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setPower(0);

        // --- 2. Shooter初期化 (PID制御版) ---
        shooter = new Shooter(hardwareMap);

        telemetry.addData("状態", "準備OK！ STARTを押してください");
        telemetry.addData("操作", "RBボタンで ON/OFF 切替");
        telemetry.addData("動作", "ON時: Intake全開 + Shooter 1000RPM");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // RBボタンのエッジ検出（押した瞬間だけ反応）
            boolean rb = gamepad1.right_bumper;
            if (rb && !prevRb) {
                isRunning = !isRunning; // トグル
            }
            prevRb = rb;

            // --- 3. モーター制御 ---
            if (isRunning) {
                // Intake: 全開 (1.0)
                intakeMotor.setPower(1.0);

                // Shooter: 1000RPM目標でPID制御
                shooter.setTargetRpm(SHOOTER_TARGET_RPM);
            } else {
                // 停止
                intakeMotor.setPower(0);
                shooter.setTargetRpm(0); // 目標0で停止
            }

            // ShooterのPID計算を更新 (loopごとに必須)
            shooter.update();

            // --- 4. テレメトリ表示 ---
            telemetry.addData("状態", isRunning ? "ON (吸引+射出準備)" : "OFF (停止)");
            telemetry.addData("Intake Power", isRunning ? "1.0 (REVERSE)" : "0.0");
            telemetry.addData("Shooter RPM", "目標: %.0f / 現在: %.0f",
                    shooter.getTargetRpm(), shooter.getCurrentRpm());
            telemetry.addData("操作", "RBボタンで ON/OFF 切替");
            telemetry.update();
        }

        // 停止時にモーターを止める
        intakeMotor.setPower(0);
        shooter.setTargetRpm(0);
    }
}