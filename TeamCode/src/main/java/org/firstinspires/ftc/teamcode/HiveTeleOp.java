package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "BIOBUZZ_HiveTeleOp_AutoAim", group = "TeleOp")
public class HiveTeleOp extends OpMode {

    // ================= 機能スイッチ =================
    static final boolean USE_SHOOTER   = false; // shooterモーターを付けたら true
    static final boolean USE_SQUEEZE   = false; // squeezeモーターを付けたら true
    static final boolean USE_LIMELIGHT = true;  // Limelight補正を使うか

    // ================= フィールド座標 [mm]（C1タイル：下段・左から3個目基準）=================
    static final double BASE_TARGET_X_MM = 1200.0;
    static final double BASE_TARGET_Y_MM = 0.0;
    static final double TILE_SIZE_MM     = 600.0; // 1タイル = 600mm

    // ================= オドメトリポッドのオフセット [mm] =================
    static final double POD_X_OFFSET_MM = 0.0;
    static final double POD_Y_OFFSET_MM = 0.0;

    // ================= タレット定数（100:30 ギア比） =================
    static final double MOTOR_TICKS_PER_REV  = 537.7;
    static final double GEAR_RATIO           = 100.0 / 30.0; // 3.3333...
    static final double TURRET_TICKS_PER_REV = MOTOR_TICKS_PER_REV * GEAR_RATIO; // 1792.33 ticks/rev
    static final int    TURRET_DIRECTION     = 1; // 逆に回るなら -1

    // 可動範囲：-300° 〜 +90°
    static final double TURRET_MIN_RAD = Math.toRadians(-300.0);
    static final double TURRET_MAX_RAD = Math.toRadians(90.0);

    // ================= Limelight 精密照準設定 =================
    static final int    TARGET_TAG_ID = -1;   // -1: 最良ターゲットのtx / 0以上: そのAprilTag IDのみ
    // ★ロックしたときタレットがターゲットから逃げるなら符号を反転（-1.0 ↔ +1.0）
    static final double VISION_AIM_SIGN = -1.0;

    static final long   VISION_MAX_STALE_MS    = 100;                  // 古いフレームは無視
    static final double VISION_MAX_TX_DEG      = 15.0;                 // これ以上ズレたものは別ターゲット扱い
    static final double VISION_MAX_TURRET_W    = Math.toRadians(20.0); // タレットがこれより速い間は目標更新しない [rad/s]
    static final double VISION_TX_DEADBAND_DEG = 0.3;                  // これ以下のtxでは更新しない（ガタつき防止）
    static final double READY_TX_DEG           = 1.0;                  // READY表示の許容誤差

    // ================= 停止判定 =================
    static final double STICK_STOP_THRESHOLD = 0.08;                 // スティックの遊び
    static final double STOP_SPEED_MM_S      = 30.0;                 // 並進速度しきい値
    static final double STOP_ROT_RAD_S       = Math.toRadians(10.0); // 旋回速度しきい値
    static final double SETTLING_TIME_SEC    = 0.15;                 // 停止後、揺れが収まるまでの待ち [秒]

    // ================= PID =================
    static final double KP = 1.2;
    static final double KI = 0.5;
    static final double KD = 0.05;
    static final double I_CLAMP   = 0.1;
    static final double MAX_POWER = 0.7;

    // ================= 静止摩擦・フィルタ =================
    static final double KS           = 0.08;
    static final double FADE_RAD     = Math.toRadians(4.0);
    static final double D_FILTER     = 0.8;
    static final double DEADBAND_RAD = Math.toRadians(0.5);

    // ================= 速度・等加速度減速プロファイル =================
    static final double MAX_SPEED_RAD = Math.toRadians(650.0);
    static final double DECEL_RAD_S2  = Math.toRadians(2500.0);
    static final double KFF           = 1.0;

    // 非対称スルーレート（加速は滑らか、減速は即座）
    static final double SLEW_UP   = 8.0;    // power/s
    static final double SLEW_DOWN = 60.0;   // power/s

    // ================= 走行スティック補正 =================
    static final double DRIVE_FORWARD_SIGN = 1.0;
    static final double DRIVE_STRAFE_SIGN  = 1.0;
    static final double DRIVE_TURN_SIGN    = 1.0;

    // ================= ハードウェア =================
    private DcMotor fl, bl, fr, br;
    private DcMotorEx turret;
    private GoBildaPinpointDriver odo;
    private Limelight3A limelight;
    private CRServo sqL, sqR;   // USE_SQUEEZE=false の間は null
    private Shooter shooter;    // USE_SHOOTER=false の間は null

    // ================= ステート変数 =================
    private double targetX = BASE_TARGET_X_MM;
    private double targetY = BASE_TARGET_Y_MM;
    private String startTileName = "C1 (下段・左から3個目 / HIVE正面)";

    // タレット制御
    private double integral     = 0.0;
    private double lastError    = 0.0;
    private double dFiltered    = 0.0;
    private double lastPower    = 0.0;
    private double lastHeading  = 0.0;
    private double headRateF    = 0.0;
    private double lastSetpoint = 0.0;

    // Limelight
    private boolean visionEnabled     = true;
    private double  lastLLTimestamp   = -1;
    private double  visionSetpoint    = 0.0;
    private boolean wasStationaryLock = false;

    // 停止判定
    private double lastX = 0.0, lastY = 0.0;
    private double speedF = 0.0; // 並進速度 [mm/s]（ローパス後）
    private final ElapsedTime stationaryTimer = new ElapsedTime();

    // その他
    private boolean firing = false;
    private double shooterPower = 0.8;
    private boolean prevRb, prevU, prevD, prevYaw, prevLb;

    private final ElapsedTime dtTimer = new ElapsedTime();

    @Override
    public void init() {
        // --- 走行モーター ---
        fl = hardwareMap.get(DcMotor.class, "frontLeftMotor");
        bl = hardwareMap.get(DcMotor.class, "backLeftMotor");
        fr = hardwareMap.get(DcMotor.class, "frontRightMotor");
        br = hardwareMap.get(DcMotor.class, "backRightMotor");
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{fl, bl, fr, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }

        // --- タレット（名前: "turret_motor"） ---
        turret = hardwareMap.get(DcMotorEx.class, "turret_motor");
        turret.setDirection(DcMotor.Direction.FORWARD);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // スタート向き = 0°
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0);

        // --- Pinpoint odo（名前: "odo"） ---
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setOffsets(POD_X_OFFSET_MM, POD_Y_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();

        // --- Limelight 3A（名前: "limelight"） ---
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);      // AprilTag用パイプライン
        limelight.setPollRateHz(100);
        limelight.start();

        // --- Squeeze（モーターが無いときはスキップ） ---
        if (USE_SQUEEZE) {
            sqL = hardwareMap.crservo.get("left_squeeze_motor");
            sqR = hardwareMap.crservo.get("right_squeeze_motor");
            sqL.setDirection(DcMotorSimple.Direction.REVERSE);
            sqL.setPower(0);
            sqR.setPower(0);
        }

        // --- Shooter（モーターが無いときはスキップ） ---
        if (USE_SHOOTER) {
            shooter = new Shooter(hardwareMap);
        }
    }

    @Override
    public void init_loop() {
        odo.update();
        lastHeading = odo.getHeading(AngleUnit.RADIANS);
        lastX = odo.getPosX(DistanceUnit.MM);
        lastY = odo.getPosY(DistanceUnit.MM);
        dtTimer.reset();
        stationaryTimer.reset();

        // 開始タイルの選択（未選択時は C1）
        if (gamepad1.a) {
            targetX = BASE_TARGET_X_MM;
            targetY = 0.0;
            startTileName = "C1 (左から3個目 / HIVE正面)";
        } else if (gamepad1.x) {
            targetX = BASE_TARGET_X_MM;
            targetY = -TILE_SIZE_MM;
            startTileName = "B1 (左から2個目 / HIVEの1タイル左)";
        } else if (gamepad1.b) {
            targetX = BASE_TARGET_X_MM;
            targetY = TILE_SIZE_MM;
            startTileName = "D1 (左から4個目 / 赤HIVEの1タイル右)";
        }

        telemetry.addLine("Ready. スタート位置に置いて START");
        telemetry.addData("開始位置", startTileName);
        telemetry.addData("Limelight", (limelight.getStatus() != null) ? "接続OK" : "通信確認中");
        telemetry.addData("Shooter", USE_SHOOTER ? "有効" : "無効 (USE_SHOOTER=false)");
        telemetry.addData("Squeeze", USE_SQUEEZE ? "有効" : "無効 (USE_SQUEEZE=false)");
        telemetry.addData("odo status", odo.getDeviceStatus());
        telemetry.update();
    }

    @Override
    public void start() {
        dtTimer.reset();
        stationaryTimer.reset();
    }

    @Override
    public void loop() {
        odo.update();

        // Y または Options ボタンで位置・角度をリセット
        boolean yawBtn = gamepad1.options || gamepad1.y;
        if (yawBtn && !prevYaw) {
            odo.resetPosAndIMU();
            lastHeading = 0.0;
            headRateF   = 0.0;
            lastX = 0.0;
            lastY = 0.0;
            speedF = 0.0;
            stationaryTimer.reset();
        }
        prevYaw = yawBtn;

        // 左バンパーでビジョン補正 ON/OFF
        boolean lb = gamepad1.left_bumper;
        if (lb && !prevLb) visionEnabled = !visionEnabled;
        prevLb = lb;

        double x       = odo.getPosX(DistanceUnit.MM);
        double y       = odo.getPosY(DistanceUnit.MM);
        double heading = odo.getHeading(AngleUnit.RADIANS);

        double dt = clamp(dtTimer.seconds(), 0.002, 0.05);
        dtTimer.reset();

        // ---------- 1. タレット現在角・角速度（100:30ギア比適用） ----------
        double turretAngle = TURRET_DIRECTION * turret.getCurrentPosition()
                / TURRET_TICKS_PER_REV * 2.0 * Math.PI;
        double turretW = TURRET_DIRECTION * turret.getVelocity()
                / TURRET_TICKS_PER_REV * 2.0 * Math.PI;

        // ---------- 2. 旋回フィードフォワード（停止判定にも使うので先に計算） ----------
        double headRate = wrap(heading - lastHeading) / dt;
        lastHeading = heading;
        headRateF += 0.15 * (headRate - headRateF);
        double vFF = -headRateF;

        // ---------- 3. 走行スティック入力と停止判定 ----------
        double joyY  = -gamepad1.left_stick_y * DRIVE_FORWARD_SIGN;
        double joyX  =  gamepad1.left_stick_x * DRIVE_STRAFE_SIGN;
        double joyRx =  gamepad1.right_stick_x * DRIVE_TURN_SIGN;

        boolean isDriverOperating = (Math.hypot(joyX, joyY) > STICK_STOP_THRESHOLD)
                || (Math.abs(joyRx) > STICK_STOP_THRESHOLD);

        double inst = Math.hypot(x - lastX, y - lastY) / dt;
        speedF += 0.3 * (inst - speedF);
        lastX = x;
        lastY = y;
        boolean slow = speedF < STOP_SPEED_MM_S && Math.abs(headRateF) < STOP_ROT_RAD_S;

        if (isDriverOperating || !slow) {
            stationaryTimer.reset(); // 操作中・動いている間はリセットし続ける
        }
        boolean isRobotStationary = stationaryTimer.seconds() > SETTLING_TIME_SEC;

        // ---------- 4. Limelight ターゲット取得 ----------
        LLResult llResult = limelight.getLatestResult();
        double llTx = Double.NaN;
        if (llResult != null && llResult.isValid()
                && llResult.getStaleness() <= VISION_MAX_STALE_MS) {
            llTx = extractTx(llResult);
        }
        boolean seeTarget = !Double.isNaN(llTx) && Math.abs(llTx) < VISION_MAX_TX_DEG;

        // ---------- 5. 目標角 (setpoint) と 誤差 (error) の決定 ----------
        double setpoint;
        double error;
        String aimStatus;
        boolean visionLockNow = false;

        if (USE_LIMELIGHT && visionEnabled && isRobotStationary && seeTarget) {
            // 【完全停止中 かつ ターゲット検出時】Limelightで精密照準（tx → 0）
            aimStatus = "VISION LOCK (Limelight精密微調整)";
            visionLockNow = true;

            if (!wasStationaryLock) {
                integral  = 0.0;
                dFiltered = 0.0;
                visionSetpoint = lastSetpoint; // まずオドメトリ目標まで動き切る
            }

            // 新しいフレームが来たとき、かつタレットが遅いときだけ目標を更新
            if (llResult.getTimestamp() != lastLLTimestamp) {
                lastLLTimestamp = llResult.getTimestamp();
                if (Math.abs(turretW) < VISION_MAX_TURRET_W
                        && Math.abs(llTx) > VISION_TX_DEADBAND_DEG) {
                    double visionError = VISION_AIM_SIGN * Math.toRadians(llTx);
                    visionSetpoint = clamp(turretAngle + visionError,
                            TURRET_MIN_RAD, TURRET_MAX_RAD);
                }
            }

            setpoint = visionSetpoint;
            error = setpoint - turretAngle;
            wasStationaryLock = true;

        } else {
            // 【走行中、停止直後、または未検出時】オドメトリで大まかに追従
            if (isDriverOperating || !slow) {
                aimStatus = "MOVING (オドメトリ追従中)";
            } else if (!isRobotStationary) {
                aimStatus = "SETTLING (揺れ収まり待ち...)";
            } else if (!visionEnabled) {
                aimStatus = "ODO TRACK (ビジョンOFF)";
            } else {
                aimStatus = "ODO TRACK (ターゲット未検出)";
            }

            double targetFieldAngle = Math.atan2(targetY - y, targetX - x);
            setpoint = selectSetpoint(targetFieldAngle - heading, lastSetpoint);
            error = setpoint - turretAngle;

            wasStationaryLock = false;
        }

        // 目標角の折り返し（360度ジャンプ）時の微分スパイク防止
        if (Math.abs(setpoint - lastSetpoint) > Math.PI) {
            lastError = error;
            dFiltered = 0.0;
            integral  = 0.0;
        }
        lastSetpoint = setpoint;

        double absErr = Math.abs(error);

        // ---------- 6. フィードバック（PID + 残り角度による等加速度制限） ----------
        double fb = 0.0;
        if (absErr >= DEADBAND_RAD) {
            if (error * lastError < 0.0) integral = 0.0;
            integral = clamp(integral + error * dt, -I_CLAMP, I_CLAMP);

            double rawD = (error - lastError) / dt;
            dFiltered = D_FILTER * dFiltered + (1.0 - D_FILTER) * rawD;

            double ks = KS * clamp((absErr - DEADBAND_RAD) / FADE_RAD, 0.0, 1.0);
            fb = KP * error + KI * integral + KD * dFiltered + Math.signum(error) * ks;

            double pCapErr = Math.min(1.0,
                    Math.sqrt(2.0 * DECEL_RAD_S2 * absErr) / MAX_SPEED_RAD) * MAX_POWER;
            fb = clamp(fb, -pCapErr, pCapErr);
        } else {
            dFiltered = 0.0;
        }
        lastError = error;

        // ---------- 7. 出力合成 ----------
        double power = clamp(KFF * vFF / MAX_SPEED_RAD + fb, -MAX_POWER, MAX_POWER);

        // リミット(-300° / +90°)手前の速度制限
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

        // ---------- 8. 非対称スルーレート ----------
        if (Math.abs(power) > Math.abs(lastPower)) {
            double step = SLEW_UP * dt;       // 加速は滑らか
            power = clamp(power, lastPower - step, lastPower + step);
        } else {
            double step = SLEW_DOWN * dt;     // 減速は即座
            power = clamp(power, lastPower - step, lastPower + step);
        }

        // ---------- 9. ハードリミット保護 ----------
        if (turretAngle > TURRET_MAX_RAD)       power = Math.min(power, 0.0);
        else if (turretAngle < TURRET_MIN_RAD)  power = Math.max(power, 0.0);

        if ((turretAngle >= TURRET_MAX_RAD && power > 0.0)
                || (turretAngle <= TURRET_MIN_RAD && power < 0.0)) {
            power = 0.0;
            integral = 0.0;
        }
        lastPower = power;

        turret.setPower(TURRET_DIRECTION * power);

        // ---------- 10. Shooter & Squeeze ----------
        boolean rb = gamepad1.right_bumper;
        if (rb && !prevRb) firing = !firing;
        prevRb = rb;

        boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down;
        if (u && !prevU) shooterPower = Math.min(1.0, shooterPower + 0.05);
        if (d && !prevD) shooterPower = Math.max(0.0, shooterPower - 0.05);
        prevU = u;
        prevD = d;

        if (USE_SHOOTER) {
            shooter.setPower(firing ? shooterPower : 0.0);
            shooter.update();
        }
        if (USE_SQUEEZE) {
            sqL.setPower(firing ? 1.0 : 0.0);
            sqR.setPower(firing ? 1.0 : 0.0);
        }

        // ---------- 11. 走行制御（フィールド指向メカナム） ----------
        double rotX = joyX * Math.cos(-heading) - joyY * Math.sin(-heading);
        double rotY = joyX * Math.sin(-heading) + joyY * Math.cos(-heading);
        rotX *= 1.1; // メカナム横滑り補正
        double den = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(joyRx), 1.0);
        fl.setPower((rotY + rotX + joyRx) / den);
        bl.setPower((rotY - rotX + joyRx) / den);
        fr.setPower((rotY - rotX - joyRx) / den);
        br.setPower((rotY + rotX - joyRx) / den);

        // ---------- 12. テレメトリ ----------
        boolean ready = visionLockNow && Math.abs(llTx) < READY_TX_DEG;
        telemetry.addData("照準状態", aimStatus);
        telemetry.addData("Vision", visionEnabled ? "ON (左バンパーで切替)" : "OFF (左バンパーで切替)");
        telemetry.addData("READY", ready ? "YES" : "no");
        telemetry.addData("Limelight tx",
                Double.isNaN(llTx) ? "---" : String.format("%.2f deg", llTx));
        telemetry.addData("x/y [mm]", "%.0f / %.0f", x, y);
        telemetry.addData("heading [deg]", "%.1f", Math.toDegrees(heading));
        telemetry.addData("speed [mm/s]", "%.0f", speedF);
        telemetry.addData("turret [deg]", "%.1f (setpoint: %.1f)",
                Math.toDegrees(turretAngle), Math.toDegrees(setpoint));
        telemetry.addData("error [deg]", "%.2f (power: %.2f)", Math.toDegrees(error), power);
        telemetry.addData("Firing", "%s (%.2f)%s", firing ? "ON" : "OFF", shooterPower,
                USE_SHOOTER ? "" : " [shooter無効]");
        telemetry.update();
    }

    @Override
    public void stop() {
        fl.setPower(0); bl.setPower(0); fr.setPower(0); br.setPower(0);
        turret.setPower(0);
        if (USE_SHOOTER) shooter.setPower(0);
        if (USE_SQUEEZE) {
            sqL.setPower(0);
            sqR.setPower(0);
        }
        limelight.stop();
    }

    /** 使うターゲットのtx[deg]を返す。見つからなければNaN */
    private static double extractTx(LLResult r) {
        if (TARGET_TAG_ID < 0) {
            return r.getTx();
        }
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (f.getFiducialId() == TARGET_TAG_ID) {
                return f.getTargetXDegrees();
            }
        }
        return Double.NaN;
    }

    /** 目標角を [-300°, +90°] の範囲に収める */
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