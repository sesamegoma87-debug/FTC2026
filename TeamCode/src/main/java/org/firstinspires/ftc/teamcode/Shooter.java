package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** PID制御付きシューター（goBILDA 5203-6000RPM用 / 300〜1500RPM制限） */
public class Shooter {
    private static final double PPR = 145.1; // 既存コードから踏襲

    private final DcMotorEx motor;
    private double targetRpm = -1.0; // -1 = 手動モード、0以上 = PIDモード
    private double currentRpm = 0.0;

    // RPM制限
    private static final double MIN_RPM = 300.0;
    private static final double MAX_RPM = 1500.0;

    // PIDパラメータ
    private static final double KP = 0.0015;
    private static final double KI = 0.0005;
    private static final double KD = 0.0001;
    private static final double I_CLAMP = 0.2;
    private static final double MAX_POWER = 1.0;

    private double integral = 0.0;
    private double lastError = 0.0;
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
                double pTerm = KP * error;
                integral += error * dt;
                integral = clamp(integral, -I_CLAMP, I_CLAMP);
                double iTerm = KI * integral;
                double derivative = (error - lastError) / dt;
                double dTerm = KD * derivative;

                double power = pTerm + iTerm + dTerm;
                power = clamp(power, -MAX_POWER, MAX_POWER);
                motor.setPower(power);
            } else {
                motor.setPower(0);
                integral = 0;
            }
            lastError = error;
        }
    }

    public double getCurrentRpm() {
        return currentRpm;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}