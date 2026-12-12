package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "TurretTest_1232 (Squeeze抜き)", group = "Test")
public class TurretTest extends LinearOpMode {

    // ================= フィールド座標 [mm]（C1タイル：HIVE正面基準）=================
    static final double TARGET_X_MM = 1200.0; // スタート正面 1.2m が赤いHIVE
    static final double TARGET_Y_MM = 0.0;

    // ================= 🔫 タレット定数（★ 実測値 1232 ticks を直接適用） =================
    static final double TURRET_TICKS_PER_REV = 1232.0; // ★ 実測で判明した真の1周Ticks数！
    static final int    TURRET_DIRECTION     = +1;     // 逆に回るなら -1

    // ★★★ 可動範囲：-300° 〜 +90° ★★★
    static final double TURRET_MIN_RAD = Math.toRadians(-300.0);
    static final double TURRET_MAX_RAD = Math.toRadians(+90.0);

    // ================= PID & 等加速度減速プロファイル =================
    static final double KP = 1.2;
    static final double KI = 0.5;
    static final double KD = 0.05;
    static final double I_CLAMP   = 0.1;
    static final double MAX_POWER = 0.7;

    static final double KS           = 0.08;
    static final double FADE_RAD     = Math.toRadians(4.0);
    static final double D_FILTER     = 0.8;
    static final double DEADBAND_RAD = Math.toRadians(0.5);

    static final double MAX_SPEED_RAD = Math.toRadians(650.0);
    static final double DECEL_RAD_S2  = Math.toRadians(2500.0);
    static final double KFF           = 1.0;

    static final double SLEW_UP   = 8.0;    // power/s (加速)
    static final double SLEW_DOWN = 60.0;   // power/s (減速・即座にブレーキ)

    // ================= ハードウェア =================
    private DcMotorEx turret;
    private GoBildaPinpointDriver odo;
    private DcMotor fl, bl, fr, br;
    private boolean hasDriveMotors = false;

    // ================= ステート変数 =================
    private double integral     = 0.0;
    private double lastError    = 0.0;
    private double dFiltered    = 0.0;
    private double lastPower    = 0.0;
    private double lastHeading  = 0.0;
    private double headRateF    = 0.0;
    private double lastSetpoint = 0.0;

    private final ElapsedTime dtTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // --- 1. タレットの初期化 ---
        turret = hardwareMap.get(DcMotorEx.class, "turret_motor");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0);

        // --- 2. Pinpoint odo の初期化 ---
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setOffsets(0.0, 0.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        // --- 3. 走行モーター (無ければスルーしてエラー回避) ---
        try {
            fl = hardwareMap.get(DcMotor.class, "frontLeftMotor");
            bl = hardwareMap.get(DcMotor.class, "backLeftMotor");
            fr = hardwareMap.get(DcMotor.class, "frontRightMotor");
            br = hardwareMap.get(DcMotor.class, "backRightMotor");
            fl.setDirection(DcMotorSimple.Direction.REVERSE);
            bl.setDirection(DcMotorSimple.Direction.REVERSE);
            for (DcMotor m : new DcMotor[]{fl, bl, fr, br}) {
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            hasDriveMotors = true;
        } catch (Exception e) {
            hasDriveMotors = false;
        }

        telemetry.addLine("IMU キャリブレーション中... 動かさないで");
        telemetry.update();

        odo.resetPosAndIMU();
        sleep(1000);
        odo.update();

        telemetry.addLine("Ready! タレットを正面に向けて START を押してください");
        telemetry.addData("確定Ticks/Rev", "%.1f ticks (実測値)", TURRET_TICKS_PER_REV);
        telemetry.addData("可動範囲", "-300 deg 〜 +90 deg");
        telemetry.addData("odo status", odo.getDeviceStatus());
        telemetry.update();

        waitForStart();

        lastHeading = odo.getHeading(AngleUnit.RADIANS);
        dtTimer.reset();
        telemetryTimer.reset();

        while (opModeIsActive()) {
            odo.update();

            // Y または Options ボタンで位置・角度をリセット
            if (gamepad1.options || gamepad1.y) {
                odo.resetPosAndIMU();
                lastHeading = 0.0;
                headRateF = 0.0;
            }

            double x       = odo.getPosX(DistanceUnit.MM);
            double y       = odo.getPosY(DistanceUnit.MM);
            double heading = odo.getHeading(AngleUnit.RADIANS);

            double dt = clamp(dtTimer.seconds(), 0.002, 0.05);
            dtTimer.reset();

            // ---------- 現在角（実測値 1232 ticks 適用）----------
            double turretAngle = TURRET_DIRECTION * turret.getCurrentPosition()
                    / TURRET_TICKS_PER_REV * 2.0 * Math.PI;

            // ---------- 目標方位の計算 (-300° 〜 +90°) ----------
            double targetFieldAngle = Math.atan2(TARGET_Y_MM - y, TARGET_X_MM - x);
            double setpoint = selectSetpoint(targetFieldAngle - heading, lastSetpoint);

            if (Math.abs(setpoint - lastSetpoint) > Math.PI) {
                lastError = setpoint - turretAngle;
                dFiltered = 0.0;
                integral  = 0.0;
            }
            lastSetpoint = setpoint;

            // ---------- 誤差 ----------
            double error  = setpoint - turretAngle;
            double absErr = Math.abs(error);

            // ---------- 旋回フィードフォワード ----------
            double headRate = wrap(heading - lastHeading) / dt;
            lastHeading = heading;
            headRateF += 0.15 * (headRate - headRateF);
            double vFF = -headRateF;

            // ---------- フィードバック (PID + 残り角度減速) ----------
            double fb = 0.0;
            if (absErr >= DEADBAND_RAD) {
                if (error * lastError < 0.0) integral = 0.0;
                integral = clamp(integral + error * dt, -I_CLAMP, I_CLAMP);

                double rawD = (error - lastError) / dt;
                dFiltered = D_FILTER * dFiltered + (1.0 - D_FILTER) * rawD;

                double ks = KS * clamp((absErr - DEADBAND_RAD) / FADE_RAD, 0.0, 1.0);
                fb = KP * error + KI * integral + KD * dFiltered + Math.signum(error) * ks;

                // 残り角度に応じた等加速度減速キャップ（行き過ぎ防止）
                double pCapErr = Math.min(1.0,
                        Math.sqrt(2.0 * DECEL_RAD_S2 * absErr) / MAX_SPEED_RAD) * MAX_POWER;
                fb = clamp(fb, -pCapErr, pCapErr);
            } else {
                dFiltered = 0.0;
            }
            lastError = error;

            // ---------- 合成 ----------
            double power = clamp(KFF * vFF / MAX_SPEED_RAD + fb, -MAX_POWER, MAX_POWER);

            // リミット(-300° / +90°)手前での減速キャップ
            if (power > 0.0) {
                double room = Math.max(0.0, TURRET_MAX_RAD - turretAngle);
                double cap  = Math.min(1.0,
                        Math.sqrt(2.0 * DECEL_RAD_S2 * room) / MAX_SPEED_RAD) * MAX_POWER;
                power = Math.min(power, cap);
            } else if (power < 0.0) {
                double room = Math.max(0.0, turretAngle - TURRET_MIN_RAD);
                double cap  = Math.min(1.0,
                        Math.sqrt(2.0 * DECEL_RAD_S2 * room) / MAX_SPEED_RAD) * MAX_POWER;
                power = Math.max(power, -cap);
            }

            // ---------- 非対称スルーレート ----------
            if (Math.abs(power) > Math.abs(lastPower)) {
                double step = SLEW_UP * dt;
                power = clamp(power, lastPower - step, lastPower + step);
            } else {
                double step = SLEW_DOWN * dt;
                power = clamp(power, lastPower - step, lastPower + step);
            }

            // ---------- リミット端の保護 ----------
            if (turretAngle > TURRET_MAX_RAD)       power = Math.min(power, 0.0);
            else if (turretAngle < TURRET_MIN_RAD)  power = Math.max(power, 0.0);

            if ((turretAngle >= TURRET_MAX_RAD && power > 0.0)
                    || (turretAngle <= TURRET_MIN_RAD && power < 0.0)) {
                power = 0.0;
                integral = 0.0;
            }
            lastPower = power;

            turret.setPower(TURRET_DIRECTION * power);

            // ---------- 走行 (モーターがある場合のみ) ----------
            if (hasDriveMotors) {
                double joyY  = -gamepad1.left_stick_y;
                double joyX  =  gamepad1.left_stick_x;
                double joyRx =  gamepad1.right_stick_x;

                double rotX = joyX * Math.cos(-heading) - joyY * Math.sin(-heading);
                double rotY = joyX * Math.sin(-heading) + joyY * Math.cos(-heading);
                rotX *= 1.1;
                double den = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(joyRx), 1.0);
                fl.setPower((rotY + rotX + joyRx) / den);
                bl.setPower((rotY - rotX + joyRx) / den);
                fr.setPower((rotY - rotX - joyRx) / den);
                br.setPower((rotY + rotX - joyRx) / den);
            }

            // ---------- テレメトリ ----------
            if (telemetryTimer.seconds() >= 0.1) {
                telemetryTimer.reset();
                telemetry.addData("X / Y [mm]", "%.0f / %.0f", x, y);
                telemetry.addData("Heading [deg]", "%.1f", Math.toDegrees(heading));
                telemetry.addData("Turret [deg]", "%.1f (目標: %.1f)",
                        Math.toDegrees(turretAngle), Math.toDegrees(setpoint));
                telemetry.addData("Error [deg]", "%.2f (Power: %.2f)", Math.toDegrees(error), power);
                telemetry.addData("Raw Ticks", turret.getCurrentPosition());
                telemetry.update();
            }
        }

        turret.setPower(0);
        if (hasDriveMotors) {
            fl.setPower(0); bl.setPower(0); fr.setPower(0); br.setPower(0);
        }
    }

    private static double selectSetpoint(double desiredRad, double prevSetpoint) {
        double unwrapped = prevSetpoint + wrap(desiredRad - prevSetpoint);
        while (unwrapped > TURRET_MAX_RAD) unwrapped -= 2.0 * Math.PI;
        while (unwrapped < TURRET_MIN_RAD) unwrapped += 2.0 * Math.PI;
        return clamp(unwrapped, TURRET_MIN_RAD, TURRET_MAX_RAD);
    }

    private static double wrap(double a) {
        while (a >  Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}