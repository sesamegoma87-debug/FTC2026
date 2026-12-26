package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

@Autonomous(name = "BIOBUZZ_HiveAuto", group = "Auto")
public class HiveAuto extends LinearOpMode {

    // ================= 戦略パラメータ =================
    static final boolean ALLIANCE_RED_DEFAULT = true;
    static final double SHOOT_RPM        = 330.0;
    static final int    BALLS            = 3;
    static final double FIRE_SEC_PER_BALL= 0.6;
    static final double GAP_SEC          = 0.15;
    static final double AIM_TIMEOUT_SEC  = 6.0;   // ★ 4→6 秒に延長
    static final double SPIN_TIMEOUT_SEC = 6.0;   // ★ 4→6 秒に延長
    static final double RPM_TOL          = 50.0;
    static final double DRIVE_FORWARD_MM = 0.0;    // 0=走行しない（未検証）
    static final double DRIVE_TIMEOUT    = 3.0;

    // ================= タレット / 座標（TeleOp と統一・実測値） =================
    static final int TURRET_POWER_SIGN = +1;
    // ★ C1 は実測（GeneratedAuto: x=-14.5in, y=-61.5in, 向き 90°）。1in=25.4mm
    //   B1/D1 は C1 の Y±600mm の推測・要確認
    static final double C1_X = -368.3,  C1_Y = -1562.1, C1_H = Math.PI / 2.0;
    static final double B1_X = -368.3,  B1_Y = -962.1,  B1_H = Math.PI / 2.0;
    static final double D1_X = -368.3,  D1_Y = -2162.1, D1_H = Math.PI / 2.0;

    static final double SUPPORT_POS = 0.8;
    static final double POD_X_OFFSET_MM = 99.95;
    static final double POD_Y_OFFSET_MM = -150.50;

    // ================= 走行ゲイン（optional drive 用） =================
    static final double KP_D = 0.002;
    static final double KP_H = 2.0;
    static final double DRIVE_CAP = 0.4;

    // ================= ハード =================
    private DcMotor fl, bl, fr, br;
    private DcMotorEx turret;
    private GoBildaPinpointDriver odo;
    private Limelight3A limelight;
    private DcMotor intake;
    private Servo support;
    private Shooter shooter;
    private LimelightTurretController ctrl;

    private boolean red = ALLIANCE_RED_DEFAULT;
    private int tile = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        initHardware();

        // ---- INIT 中: アライアンス / タイル選択 ----
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.a) red = true;
            if (gamepad1.b) red = false;
            if (gamepad1.dpad_up) tile = 0;
            if (gamepad1.dpad_left) tile = 1;
            if (gamepad1.dpad_right) tile = 2;
            telemetry.addData("アライアンス", red ? "赤(A)" : "青(B)");
            telemetry.addData("タイル", tile == 0 ? "C1(↑)" : tile == 1 ? "B1(←)" : "D1(→)");
            telemetry.addData("RPM / 発射数", "%.0f / %d", SHOOT_RPM, BALLS);
            telemetry.addData("走行[mm]", "%.0f (0=しない)", DRIVE_FORWARD_MM);
            telemetry.addData("turret [deg] (≈-90 なら正常)",
                    Math.toDegrees(LimelightTurretController.ticksToRad(turret.getCurrentPosition())));
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        ctrl.setAlliance(red);
        ctrl.setStart(tile == 0 ? C1_X : tile == 1 ? B1_X : D1_X,
                tile == 0 ? C1_Y : tile == 1 ? B1_Y : D1_Y,
                tile == 0 ? C1_H : tile == 1 ? B1_H : D1_H);
        ctrl.reset();
        loopTimer.reset();
        waitForStart();
        if (isStopRequested()) return;

        // ---- Phase 1: 任意走行 ----
        if (DRIVE_FORWARD_MM != 0.0) driveForward(DRIVE_FORWARD_MM, DRIVE_TIMEOUT);

        // ---- Phase 2: 照準 + spin-up ----
        ElapsedTime phase = new ElapsedTime();
        shooter.setTargetRpm(SHOOT_RPM);
        boolean aimed = false, spun = false;
        while (opModeIsActive() && phase.seconds() < Math.max(AIM_TIMEOUT_SEC, SPIN_TIMEOUT_SEC)) {
            double dt = tick();
            controlTurret(dt);
            shooter.update();
            aimed = ctrl.isReady();
            spun = Math.abs(shooter.getCurrentRpm() - SHOOT_RPM) < RPM_TOL;

            // ★ テレメトリ強化
            telemetry.addData("Phase", "AIM+SPIN");
            telemetry.addData("READY / RPM 到達", "%s / %s", aimed, spun);
            telemetry.addData("モード / 距離", "%s / %.2f", ctrl.getMode(), ctrl.getDistance());
            telemetry.addData("タグ 全/自軍/先頭 ID", "%d / %d / %d",
                    getTotalTags(), getAcceptedTags(), getFirstId());
            telemetry.addData("turret/setpoint [deg]", "%.1f / %.1f",
                    Math.toDegrees(LimelightTurretController.ticksToRad(turret.getCurrentPosition())),
                    Math.toDegrees(ctrl.getSetpoint()));
            telemetry.addData("error [deg]", "%.2f", Math.toDegrees(ctrl.getError()));
            telemetry.addData("locked", ctrl.isLocked());
            telemetry.update();

            if (aimed && spun) break;
        }

        // ---- Phase 3: 発射 ----
        for (int i = 0; i < BALLS && opModeIsActive(); i++) {
            ElapsedTime fire = new ElapsedTime();
            while (opModeIsActive() && fire.seconds() < FIRE_SEC_PER_BALL) {
                double dt = tick();
                controlTurret(dt);
                shooter.setTargetRpm(SHOOT_RPM);
                shooter.update();
                intake.setPower(1.0);
                telemetry.addData("Phase", "FIRE " + (i + 1) + "/" + BALLS);
                telemetry.addData("READY", ctrl.isReady());
                telemetry.addData("モード", ctrl.getMode());
                telemetry.update();
            }
            intake.setPower(0.0);
            ElapsedTime gap = new ElapsedTime();
            while (opModeIsActive() && gap.seconds() < GAP_SEC) {
                double dt = tick();
                controlTurret(dt);
                shooter.update();
                telemetry.update();
            }
        }

        // ---- Phase 4: 停止 ----
        stopAll();
        telemetry.addData("Phase", "DONE");
        telemetry.update();
    }

    // ================= 毎ループ共通 =================
    private int totalTags = 0, acceptedTags = 0, firstId = -1;

    private double tick() {
        odo.update();
        double dt = clamp(loopTimer.seconds(), 0.002, 0.05);
        loopTimer.reset();
        ctrl.setPose(odo.getPosX(DistanceUnit.MM), odo.getPosY(DistanceUnit.MM),
                odo.getHeading(AngleUnit.RADIANS));
        ctrl.beginFrame();
        LLResult r = limelight.getLatestResult();
        double age = 1e9;
        totalTags = 0; acceptedTags = 0; firstId = -1;
        if (r != null && r.isValid()) {
            age = r.getStaleness() / 1000.0;
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                Pose3D p = f.getTargetPoseRobotSpace();
                if (p != null) {
                    int id = f.getFiducialId();
                    totalTags++;
                    if (firstId < 0) firstId = id;
                    boolean mine = red ? (id >= 30 && id <= 37) : (id >= 38 && id <= 45);
                    if (mine) acceptedTags++;
                    ctrl.addTag(id, p.getPosition().x, p.getPosition().y, p.getPosition().z);
                }
            }
        }
        ctrl.endFrame(age);
        return dt;
    }

    private int getTotalTags() { return totalTags; }
    private int getAcceptedTags() { return acceptedTags; }
    private int getFirstId() { return firstId; }

    private void controlTurret(double dt) {
        double angle = LimelightTurretController.ticksToRad(turret.getCurrentPosition());
        double power = ctrl.update(angle, dt);
        turret.setPower(TURRET_POWER_SIGN * power);
    }

    // ================= 任意：直進（未検証・デフォルト無効） =================
    private void driveForward(double mm, double timeout) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < timeout) {
            double dt = tick();
            controlTurret(dt);
            double distErr = mm - odo.getPosX(DistanceUnit.MM);
            double headErr = wrap(0.0 - odo.getHeading(AngleUnit.RADIANS));
            double fwd = clamp(KP_D * distErr, -DRIVE_CAP, DRIVE_CAP);
            double turn = clamp(KP_H * headErr, -DRIVE_CAP, DRIVE_CAP);
            setDriveRobot(fwd, turn);
            telemetry.addData("Phase", "DRIVE");
            telemetry.addData("distErr[mm]", "%.0f", distErr);
            telemetry.update();
            if (Math.abs(distErr) < 20.0) break;
        }
        setDriveRobot(0, 0);
    }

    private void setDriveRobot(double y, double rx) {
        fl.setPower(y + rx); bl.setPower(y + rx);
        fr.setPower(y - rx); br.setPower(y - rx);
    }

    // ================= init / stop =================
    private void initHardware() {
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
        turret = hardwareMap.get(DcMotorEx.class, "turret_motor");
        turret.setDirection(DcMotor.Direction.FORWARD);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0);

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setOffsets(POD_X_OFFSET_MM, POD_Y_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();

        intake = hardwareMap.get(DcMotor.class, "intake_motor");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        support = hardwareMap.get(Servo.class, "support_motor");
        support.setDirection(Servo.Direction.REVERSE);
        support.setPosition(SUPPORT_POS);

        shooter = new Shooter(hardwareMap);
        ctrl = new LimelightTurretController();
    }

    private void stopAll() {
        setDriveRobot(0, 0);
        turret.setPower(0);
        shooter.setPower(0);
        intake.setPower(0);
        limelight.stop();
    }

    private static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}