package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Vacuum Toggle", group = "Mechanism")
public class vacuum_motor extends OpMode {

    private Servo vacuumServo;

    // ボタン押下検知用の変数
    private boolean wasCirclePressed = false;

    // 現在の状態管理: trueなら「開いた(+50度相当)」, falseなら「閉じた(0度)」
    private boolean isOpen = false;

    // サーボの位置定義 (0.0 ~ 1.0 の範囲)
    // ※ 実際の機構に合わせて、この数値を微調整してください
    private final double CLOSED_POSITION = 0.1;   // 初期位置（吸引OFF/閉じ）
    private final double OPEN_POSITION = 1;     // +50度に相当する位置（吸引ON/開き）

    @Override
    public void init() {
        // 【重要】Config上で "vacuum_motor" が SERVO として割り当てられていることを確認
        // ここが一致しないと "unable to find device" になります
        vacuumServo = hardwareMap.servo.get("vacuum_motor");

        // 起動時は必ず「閉じた」状態からスタート
        vacuumServo.setPosition(CLOSED_POSITION);
        isOpen = false;
    }

    @Override
    public void loop() {
        // --- 1. ボタンのエッジ検出（押し始めだけ反応させる） ---
        boolean isCirclePressed = gamepad1.circle;

        if (isCirclePressed && !wasCirclePressed) {
            // ボタンを押した瞬間に状態を反転
            isOpen = !isOpen;

            // 新しい状態に応じてサーボを動かす
            if (isOpen) {
                vacuumServo.setPosition(OPEN_POSITION); // +方向へ
            } else {
                vacuumServo.setPosition(CLOSED_POSITION); // -方向へ（原点復帰）
            }
        }

        // 前回のボタン状態を保存
        wasCirclePressed = isCirclePressed;

        // --- 2. テレメトリ表示（デバッグ用） ---
        telemetry.addData("Status", isOpen ? "OPEN (+50deg)" : "CLOSED (0deg)");
        telemetry.addData("Servo Pos", "%.2f", vacuumServo.getPosition());
        telemetry.update();
    }
}