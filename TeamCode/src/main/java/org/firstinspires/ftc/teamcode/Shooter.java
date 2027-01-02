package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** PID制御付きシューター（goBILDA 5203-6000RPM用 / 300〜1500RPM制限） */
public class Shooter {
    private static final double PPR = 28.0; // goBILDA 5203-2402-0001（6000 RPM、1:1）のエンコーダー

    private final DcMotorEx motor;
    private double targetRpm = -1.0; // -1 = 手動モード、0以上 = PIDモード
    private double currentRpm = 0.0;

    // RPM制限
    private static final double MIN_RPM = 300.0;
    private static final double MAX_RPM = 1500.0;

    // 出力 = フィードフォワード + P + I
    private static final double FREE_RPM = 6000.0;       // 5203-2402-0001 の無負荷回転数（12V）
    private static final double KF = 1.0 / FREE_RPM;     // 目標を保つのに要る出力の見積もり
    private static final double KP = 0.0010;
    private static final double KI = 0.0010;
    private static final double I_MAX_POWER = 0.2;       // Iが足し引きできる出力の上限
    private static final double I_ZONE_RPM = 200.0;      // 目標に近いときだけIをためる
    private static final double MAX_POWER = 1.0;

    private double integral = 0.0;     // 出力の単位（0〜1）
    private double lastTime = 0.0;

    public Shooter(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, "shoot_motor");
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);
    }

    /** 手動パワー制御（HiveTeleOp互換） */
    public void setPower(double p) {
        targetRpm = -1.0;
        motor.setPower(Math.max(-1.0, Math.min(1.0, p)));
    }

    /** PID目標RPM設定（300〜1500にクランプ） */
    public void setTargetRpm(double rpm) {
        if (rpm <= 0) {
            this.targetRpm = 0.0; // 停止
        } else {
            this.targetRpm = Math.max(MIN_RPM, Math.min(MAX_RPM, rpm));
        }
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** loop()ごとに呼ぶ */
    public void update() {
        double ticksPerSec = motor.getVelocity();
        currentRpm = (ticksPerSec / PPR) * 60.0;

        if (targetRpm >= 0) {
            double currentTime = System.currentTimeMillis() / 1000.0;
            double dt = currentTime - lastTime;
            if (dt <= 0 || dt > 0.1) dt = 0.01;
            lastTime = currentTime;

            double error = targetRpm - currentRpm;

            if (targetRpm > 0) {
                if (Math.abs(error) < I_ZONE_RPM) {
                    integral = clamp(integral + KI * error * dt, -I_MAX_POWER, I_MAX_POWER);
                }
                double power = KF * targetRpm + KP * error + integral;
                motor.setPower(clamp(power, 0.0, MAX_POWER)); // 逆転はさせない
            } else {
                motor.setPower(0);
                integral = 0;
            }
        }
    }

    public double getCurrentRpm() {
        return currentRpm;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}