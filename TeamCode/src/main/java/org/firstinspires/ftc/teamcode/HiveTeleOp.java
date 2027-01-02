package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

@TeleOp(name = "BIOBUZZ_HiveTeleOp_LL", group = "TeleOp")
public class HiveTeleOp extends OpMode {

    static final boolean USE_SHOOTER = true;
    static final boolean USE_INTAKE  = true;
    static final boolean USE_SUPPORT = true;

    static final int TURRET_POWER_SIGN = +1;   // RTテストで確認済み
    static final double MANUAL_POWER = 0.35;
    static final double MANUAL_SLOW_RAD = Math.toRadians(20.0); // 手動のとき、限界の手前20°から減速
    static final double TRIGGER_DEADZONE = 0.15;   // トリガーノイズ対策（MANUAL誤進入防止）
    static final double FORCE_ERR_RAD = Math.toRadians(2.0); // 誤差がこれ超でpower極小なら強制駆動
    static final double FORCE_POWER = 0.30;

    // C1は実測（GeneratedAuto: x=-14.5in, y=-61.5in, 向き90°）。1in=25.4mm
    // B1/D1はC1のY±600mmの推測・要確認（左右逆なら符号を入れ替え）
    static final double C1_X = -368.3,  C1_Y = -1562.1, C1_H = Math.PI / 2.0;
    static final double B1_X = -368.3,  B1_Y = -962.1,  B1_H = Math.PI / 2.0;
    static final double D1_X = -368.3,  D1_Y = -2162.1, D1_H = Math.PI / 2.0;

    static final double SUPPORT_POS = 0.8;
    static final double POD_X_OFFSET_MM = 99.95;
    static final double POD_Y_OFFSET_MM = -150.50;
    static final double STICK_DEADZONE = 0.05;

    private DcMotor fl, bl, fr, br;
    private DcMotorEx turret;
    private GoBildaPinpointDriver odo;
    private Limelight3A limelight;
    private DcMotor intakeMotor;
    private Servo supportServo;
    private Shooter shooter;
    private LimelightTurretController ctrl;

    private boolean red = true;
    private int tile = 0;
    private boolean firing = false;
    private boolean spinning = false;          // X: 弾を送らずに回すだけ
    private double shooterTargetRpm = 1000.0;  // 本当のRPM。PPR修正前の「300」は計算で約990、「400」は約1310
    private boolean supportReversed = true;
    private boolean turretAuto = false;   // START直後OFF、LBでON
    private boolean prevRb, prevU, prevD, prevYaw, prevB, prevLb, prevX, prevAlliance;
    private final ElapsedTime dtTimer = new ElapsedTime();

    // シューターの確認表示
    static final double RPM_MIN = 300.0, RPM_MAX = 1500.0, RPM_STEP = 100.0; // 上下限は Shooter.java と同じ
    static final double RPM_TOL = 50.0;        // HiveShotSystem.RPM_TOL と同じ
    private final ElapsedTime steadyTimer = new ElapsedTime();
    private final ElapsedTime windowTimer = new ElapsedTime();
    private double winMin, winMax, shownMin = Double.NaN, shownMax = Double.NaN;

    @Override
    public void init() {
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
        // 分解能と向きは Drivetrain.java の較正値にそろえる（前へ動くとX+、左へ動くとY+）
        odo.setEncoderResolution(Drivetrain.ENCODER_TICKS_PER_MM, DistanceUnit.MM);
        odo.setEncoderDirections(
                Drivetrain.X_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                Drivetrain.Y_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();

        if (USE_INTAKE) {
            intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
            intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeMotor.setPower(0);
        }
        if (USE_SUPPORT) {
            supportServo = hardwareMap.get(Servo.class, "support_motor");
            applySupportDir();
            supportServo.setPosition(SUPPORT_POS);
        }
        if (USE_SHOOTER) shooter = new Shooter(hardwareMap);

        ctrl = new LimelightTurretController();

        telemetry.addData("状態", "準備OK");
        telemetry.addData("手順", "タレット右90°でINIT。A/X/B=タイル, RB=赤青");
        telemetry.addData("シューター", "START後: X=回すだけ, RB=回す+弾送り, 十字上下=±100RPM");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        odo.update();
        dtTimer.reset();
        if (gamepad1.a) tile = 0;
        else if (gamepad1.x) tile = 1;
        else if (gamepad1.b) tile = 2;
        boolean al = gamepad1.right_bumper;
        if (al && !prevAlliance) red = !red;
        prevAlliance = al;


        telemetry.addData("アライアンス", red ? "赤(ID30-37)" : "青(ID38-45)");
        telemetry.addData("タイル", tile == 0 ? "C1" : tile == 1 ? "B1(左)" : "D1(右)");
        telemetry.addData("turret [deg] (≈-90なら正常)",
                Math.toDegrees(LimelightTurretController.ticksToRad(turret.getCurrentPosition())));
        telemetry.update();
    }

    @Override
    public void start() {
        ctrl.setAlliance(red);
        ctrl.setStart(tile == 0 ? C1_X : tile == 1 ? B1_X : D1_X,
                tile == 0 ? C1_Y : tile == 1 ? B1_Y : D1_Y,
                tile == 0 ? C1_H : tile == 1 ? B1_H : D1_H);
        ctrl.reset();
        turretAuto = false;
        prevX = gamepad1.x; prevRb = gamepad1.right_bumper; // INIT中から押したままでも回り出さない
        steadyTimer.reset();
        windowTimer.reset();
        dtTimer.reset();
    }

    @Override
    public void loop() {
        odo.update();
        double dt = clamp(dtTimer.seconds(), 0.002, 0.05);
        dtTimer.reset();

        double x = odo.getPosX(DistanceUnit.MM);
        double y = odo.getPosY(DistanceUnit.MM);
        double heading = odo.getHeading(AngleUnit.RADIANS);

        boolean yawBtn = gamepad1.options || gamepad1.y;
        if (yawBtn && !prevYaw) odo.resetPosAndIMU();
        prevYaw = yawBtn;

        boolean lb = gamepad1.left_bumper;
        if (lb && !prevLb) turretAuto = !turretAuto;
        prevLb = lb;

        // ---------- Limelight（全タグ/自軍採用/先頭IDを診断） ----------
        ctrl.setPose(x, y, heading);
        ctrl.beginFrame();
        LLResult r = limelight.getLatestResult();
        double age = 1e9;
        int totalTags = 0, acceptedTags = 0, firstId = -1;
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

        double angle = LimelightTurretController.ticksToRad(turret.getCurrentPosition());

        // ---------- タレット（診断＋FORCEフォールバック） ----------
        double manual = gamepad1.right_trigger - gamepad1.left_trigger;
        if (Math.abs(manual) < TRIGGER_DEADZONE) manual = 0.0;

        double power;
        String tMode;
        double ctrlPower = 0.0;

        if (Math.abs(manual) > TRIGGER_DEADZONE) {
            power = clamp(manual, -1, 1) * MANUAL_POWER;
            // 配線の限界に近づいたら減速する
            double room = power > 0.0 ? LimelightTurretController.MAX_RAD - angle : angle - LimelightTurretController.MIN_RAD;
            power *= clamp(room / MANUAL_SLOW_RAD, 0.0, 1.0);
            tMode = "MANUAL";
        } else if (turretAuto) {
            ctrlPower = ctrl.update(angle, dt);
            double err = ctrl.getError();
            power = ctrlPower;
            tMode = ctrl.getMode().name();
            // 目標と現在角が2°以上離れているのにpowerがほぼ0なら強制駆動
            if (Math.abs(err) > FORCE_ERR_RAD && Math.abs(power) < 0.05) {
                power = Math.signum(err) * FORCE_POWER;
                tMode += "/FORCE";
            }
        } else {
            power = 0.0;
            tMode = "HOLD(autoOFF)";
        }

        boolean inRange = angle >= LimelightTurretController.MIN_RAD
                && angle <= LimelightTurretController.MAX_RAD;

        // 配線の限界（左40°〜右450°）より外へは、手動でも回さない
        if ((angle >= LimelightTurretController.MAX_RAD && power > 0.0)
                || (angle <= LimelightTurretController.MIN_RAD && power < 0.0)) {
            power = 0.0;
            tMode += "/LIMIT";
        }

        turret.setPower(TURRET_POWER_SIGN * power);

        // ---------- Shooter/Intake/Support ----------
        boolean rb = gamepad1.right_bumper;
        if (rb && !prevRb) firing = !firing;
        prevRb = rb;
        boolean xBtn = gamepad1.x;
        if (xBtn && !prevX) spinning = !spinning;
        prevX = xBtn;
        boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down;
        if (u && !prevU) shooterTargetRpm = Math.min(RPM_MAX, shooterTargetRpm + RPM_STEP);
        if (d && !prevD) shooterTargetRpm = Math.max(RPM_MIN, shooterTargetRpm - RPM_STEP);
        prevU = u; prevD = d;
        boolean b = gamepad1.b;
        if (b && !prevB) { supportReversed = !supportReversed; applySupportDir(); }
        prevB = b;

        boolean wheelOn = spinning || firing;
        if (USE_SHOOTER) {
            shooter.setTargetRpm(wheelOn ? shooterTargetRpm : 0);
            shooter.update();
            updateRpmStats(wheelOn, shooter.getCurrentRpm());
        }
        if (USE_INTAKE) intakeMotor.setPower(firing ? 1.0 : 0.0);
        if (USE_SUPPORT) supportServo.setPosition(SUPPORT_POS);

        // ---------- 走行（絶対座標・確認済み式） ----------
        double joyY = -gamepad1.left_stick_y;
        double joyX = gamepad1.left_stick_x;
        double joyRx = gamepad1.right_stick_x;
        if (Math.abs(joyY) < STICK_DEADZONE) joyY = 0.0;
        if (Math.abs(joyX) < STICK_DEADZONE) joyX = 0.0;
        if (Math.abs(joyRx) < STICK_DEADZONE) joyRx = 0.0;

        double rotX = joyX * Math.cos(heading) + joyY * Math.sin(heading);
        double rotY = joyY * Math.cos(heading) - joyX * Math.sin(heading);
        rotX *= 1.1;
        double den = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(joyRx), 1.0);
        fl.setPower((rotY + rotX + joyRx) / den);
        bl.setPower((rotY - rotX + joyRx) / den);
        fr.setPower((rotY - rotX - joyRx) / den);
        br.setPower((rotY + rotX - joyRx) / den);

        // ---------- テレメトリ（診断） ----------
        telemetry.addData("タレット自動", turretAuto ? "ON" : "OFF");
        telemetry.addData("照準モード", tMode);
        telemetry.addData("タグ 全/自軍/先頭ID", "%d / %d / %d", totalTags, acceptedTags, firstId);
        telemetry.addData("READY / locked", "%s / %s", ctrl.isReady(), ctrl.isLocked());
        telemetry.addData("turret/setpoint [deg]", "%.1f / %.1f",
                Math.toDegrees(angle), Math.toDegrees(ctrl.getSetpoint()));
        telemetry.addData("error [deg]", "%.2f", Math.toDegrees(ctrl.getError()));
        telemetry.addData("ctrlPower/finalPower", "%.2f / %.2f", ctrlPower, power);
        telemetry.addData("rangeOK (-450〜+40)", inRange ? "YES" : "NO");
        telemetry.addData("X前+ / Y左+ [mm]", "%.0f / %.0f", x, y);
        telemetry.addData("heading [deg]", "%.1f", Math.toDegrees(heading));
        if (USE_SHOOTER) {
            telemetry.addData("Shooter RPM", "目標%.0f/現在%.0f", shooterTargetRpm, shooter.getCurrentRpm());
            telemetry.addData("直前1秒の最小/最大", "%.0f / %.0f", shownMin, shownMax);
            telemetry.addData("±50に入っている秒数", "%.1f", steadyTimer.seconds());
        }
        telemetry.addData("回転 / 弾送り", "%s / %s", wheelOn ? "ON" : "OFF", firing ? "ON" : "OFF");
        telemetry.update();
    }

    @Override
    public void stop() {
        fl.setPower(0); bl.setPower(0); fr.setPower(0); br.setPower(0);
        turret.setPower(0);
        if (USE_SHOOTER) shooter.setPower(0);
        if (USE_INTAKE) intakeMotor.setPower(0);
        limelight.stop();
    }

    /** 目標±50に入り続けている秒数と、1秒ごとの最小・最大を記録する */
    private void updateRpmStats(boolean on, double rpm) {
        if (!on || Math.abs(rpm - shooterTargetRpm) >= RPM_TOL) steadyTimer.reset();
        if (windowTimer.seconds() >= 1.0) {
            shownMin = winMin; shownMax = winMax;
            winMin = rpm; winMax = rpm;
            windowTimer.reset();
        }
        winMin = Math.min(winMin, rpm);
        winMax = Math.max(winMax, rpm);
    }

    private void applySupportDir() {
        supportServo.setDirection(supportReversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }
    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}