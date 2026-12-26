package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

@Autonomous(name = "BIOBUZZ_CombinedAuto", group = "Auto")
public class CombinedAuto extends LinearOpMode {

    // ================= 戦略パラメータ =================
    static final double SHOOT_RPM        = 330.0;   // ★ 300〜400 で調整
    static final double RPM_TOL          = 50.0;    // 到達判定幅
    static final double FIRE_SEC         = 0.6;     // 1発の発射時間
    static final double SUPPORT_POS      = 0.8;

    // ================= タレット / Limelight =================
    static final int TURRET_POWER_SIGN = +1;
    // C1 実測値 (GeneratedAuto: x=-14.5in, y=-61.5in, 向き90°) -> mm換算
    // Drivetrain は inch 基準だが、LimelightTurretController は mm 基準なので注意
    // Drivetrain の原点(スタート位置)をフィールド座標に変換する必要があるが、
    // ここでは簡易的に「スタート位置 = C1」と仮定して controller に渡す
    // 正確には Drivetrain の現在地(inch) * 25.4 + オフセット が必要
    static final double START_X_MM = -368.3;  // -14.5 * 25.4
    static final double START_Y_MM = -1562.1; // -61.5 * 25.4
    static final double START_H_RAD = Math.PI / 2.0; // 90 deg

    // ================= ハードウェア =================
    private Drivetrain drive; // GeneratedAuto で使用しているクラス
    private DcMotorEx turret;
    private Limelight3A limelight;
    private DcMotor intake;
    private Servo support;
    private Shooter shooter;
    private LimelightTurretController ctrl;
    private GoBildaPinpointDriver odo; // Drivetrain 内部で使っているものと同じインスタンスを共有するか、別で持つか
    // 注意: Drivetrain が内部で odo を生成している場合、外部からアクセスできない可能性がある。
    // その場合は Drivetrain に getOdo() を追加するか、CombinedAuto 側で別途 odo を生成して Drivetrain に渡す必要がある。
    // ここでは「Drivetrain が odo を公開している」または「別途 odo を生成して pose を同期する」前提で書く。
    // 安全策: CombinedAuto 側で odo を生成し、Drivetrain には渡さず、drive.update() 後に pose を読む。
    // しかし GeneratedAuto の Drivetrain は hardwareMap を受け取って内部で odo を作っているはず。
    // → Drivetrain.java のコードが見えないので、ここでは「drive.getX(), getY(), getHeading()」を使って pose を推算する。

    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // 1. ハードウェア初期化
        initHardware();

        telemetry.addData("状態", "準備OK");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // 2. 初期設定
        ctrl.setAlliance(true); // 赤固定 (GeneratedAuto 準拠)
        ctrl.setStart(START_X_MM, START_Y_MM, START_H_RAD);
        ctrl.reset();
        loopTimer.reset();

        // Shooter 回転開始 (Spin up)
        shooter.setTargetRpm(SHOOT_RPM);

        // --- Phase 1: 移動 & 照準 ---
        // GeneratedAuto の経路: driveTo(38, 40, 90)
        // 移動中も Turret 制御ループを回す必要があるため、
        // Drivetrain の blocking 呼び出し (driveTo) をそのまま使うと Turret が止まる。
        // → Drivetrain に非同期移動メソッドがあるか、または移動を細切れにする必要がある。
        // GeneratedAuto の Drivetrain が LinearOpMode 前提の blocking 動作なら、
        // 「移動完了後に発射」するシーケンスになる。
        // 「移動中に照準」したい場合は Drivetrain の改造が必要。
        // ここでは「移動 -> 停止 -> 照準/発射」のシーケンスで実装する (確実性優先)。
        // もし移動中に撃ちたいなら Drivetrain.update() を呼ぶループを書く必要がある。

        // Step 1: 移動 (38, 40) へ
        drive.driveTo(38, 40, 90);
        updateTurretAndShoot(false); // 移動中は撃たないが照準は更新 (もし driveTo が blocking ならここは通らない)

        // Step 2: 移動 (107.5, 19) へ
        drive.driveTo(107.5, 19, 180);

        // Step 3: 旋回
        drive.spinBy(180);

        // Step 4: 移動 (117, 9.5) へ
        drive.driveTo(117, 9.5, 0);

        // --- Phase 2: 照準 & 発射 ---
        // 最終地点で HIVE を狙って発射
        aimAndFire();

        // 3. 停止
        stopAll();
        telemetry.addData("Phase", "DONE");
        telemetry.update();
    }

    /**
     * Turret 制御と Shooter 更新を 1 フレーム分実行
     * @param fire true なら Intake も回す
     */
    private void updateTurretAndShoot(boolean fire) {
        // Drivetrain から現在位置を取得 (inch -> mm)
        // Drivetrain の座標系: スタート原点, 前+X, 左+Y, 左回り+
        // LimelightTurretController の座標系: フィールド中心原点, mm
        // 変換: Field_X = Start_X + (Drive_X * 25.4 * cos(Start_H) - Drive_Y * 25.4 * sin(Start_H)) ... など
        // 簡易化: Drivetrain の heading と pose をそのまま controller に渡すのは座標系が合わないので危険。
        // しかし GeneratedAuto の座標系 (start origin) と Controller の座標系 (field center) を bridging するには
        // 正確なオフセット計算が必要。
        // ここでは「Drivetrain の pose を mm に変換し、スタートオフセットを加算」するロジックを入れる。

        double driveX_in = drive.getX();
        double driveY_in = drive.getY();
        double driveH_deg = drive.getHeading();

        double driveX_mm = driveX_in * 25.4;
        double driveY_mm = driveY_in * 25.4;
        double driveH_rad = Math.toRadians(driveH_deg);

        // スタート姿勢 (Field 座標)
        double sx = START_X_MM;
        double sy = START_Y_MM;
        double sh = START_H_RAD;

        // Robot 現在位置 (Field 座標 mm)
        // x_field = sx + x_robot * cos(sh) - y_robot * sin(sh)
        // y_field = sy + x_robot * sin(sh) + y_robot * cos(sh)
        // h_field = sh + h_robot
        double fieldX = sx + driveX_mm * Math.cos(sh) - driveY_mm * Math.sin(sh);
        double fieldY = sy + driveX_mm * Math.sin(sh) + driveY_mm * Math.cos(sh);
        double fieldH = sh + driveH_rad;

        // Controller 更新
        double dt = clamp(loopTimer.seconds(), 0.002, 0.05);
        loopTimer.reset();

        ctrl.setPose(fieldX, fieldY, fieldH);
        ctrl.beginFrame();
        LLResult r = limelight.getLatestResult();
        double age = 1e9;
        if (r != null && r.isValid()) {
            age = r.getStaleness() / 1000.0;
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                Pose3D p = f.getTargetPoseRobotSpace();
                if (p != null) ctrl.addTag(f.getFiducialId(), p.getPosition().x, p.getPosition().y, p.getPosition().z);
            }
        }
        ctrl.endFrame(age);

        double angle = LimelightTurretController.ticksToRad(turret.getCurrentPosition());
        double power = ctrl.update(angle, dt);
        turret.setPower(TURRET_POWER_SIGN * power);

        shooter.update();
        if (fire) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0.0);
        }

        // Telemetry
        telemetry.addData("Mode", ctrl.getMode());
        telemetry.addData("Ready", ctrl.isReady());
        telemetry.addData("RPM", "%.0f / %.0f", shooter.getTargetRpm(), shooter.getCurrentRpm());
        telemetry.update();
    }

    /**
     * 照準が合うまで待ち、発射する
     */
    private void aimAndFire() {
        ElapsedTime timer = new ElapsedTime();
        boolean fired = false;

        // 最大 5 秒待つ
        while (opModeIsActive() && timer.seconds() < 5.0) {
            updateTurretAndShoot(false); // 照準合わせ

            // RPM 到達 && Ready なら発射
            if (Math.abs(shooter.getCurrentRpm() - SHOOT_RPM) < RPM_TOL && ctrl.isReady()) {
                if (!fired) {
                    // 発射開始
                    ElapsedTime fireTimer = new ElapsedTime();
                    while (opModeIsActive() && fireTimer.seconds() < FIRE_SEC) {
                        updateTurretAndShoot(true); // Intake ON
                    }
                    fired = true;
                    break; // 1 発だけ (必要ならループ)
                }
            }
        }
        intake.setPower(0);
    }

    private void initHardware() {
        // Drivetrain 初期化 (GeneratedAuto と同じ)
        drive = new Drivetrain(hardwareMap, this, telemetry);

        // Turret
        turret = hardwareMap.get(DcMotorEx.class, "turret_motor");
        turret.setDirection(DcMotor.Direction.FORWARD);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0);

        // Limelight
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();

        // Intake
        intake = hardwareMap.get(DcMotor.class, "intake_motor");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        // Support
        support = hardwareMap.get(Servo.class, "support_motor");
        support.setDirection(Servo.Direction.REVERSE);
        support.setPosition(SUPPORT_POS);

        // Shooter
        shooter = new Shooter(hardwareMap);

        // Controller
        ctrl = new LimelightTurretController();
    }

    private void stopAll() {
        drive.stop();
        turret.setPower(0);
        shooter.setPower(0);
        intake.setPower(0);
        limelight.stop();
    }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}