package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

/**
 * 発射・照準サブシステム（呼ばれる側）。
 * turretEnabled=false の間タレットは保持（power 0）・照準計算もしない。
 * squeeze は shoot_motor の回転と連動。
 */
public final class HiveShotSystem {

    public static final double RPM_TOL   = 50.0;    // ±50
    public static final double SPIN_BOOST = 150.0;  // 上昇中ブースト
    public static final int TURRET_POWER_SIGN = +1;
    public static final double SUPPORT_POS = 0.8;

    private final DcMotorEx turret;
    private final Limelight3A limelight;
    private final DcMotor intake;
    private final Servo support;
    private final Shooter shooter;
    private final Squeezer squeezer;
    private final LimelightTurretController ctrl;

    private volatile double spinRpm = 0.0;
    private volatile boolean firing = false;
    private volatile boolean turretEnabled = false;   // ★ 既定OFF

    private int totalTags = 0, acceptedTags = 0, firstId = -1;
    private boolean red = true;

    public HiveShotSystem(HardwareMap hw) {
        turret = hw.get(DcMotorEx.class, "turret_motor");
        turret.setDirection(DcMotor.Direction.FORWARD);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0);

        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();

        intake = hw.get(DcMotor.class, "intake_motor");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        support = hw.get(Servo.class, "support_motor");
        support.setDirection(Servo.Direction.REVERSE);
        support.setPosition(SUPPORT_POS);

        shooter = new Shooter(hw);
        squeezer = new Squeezer(hw);
        ctrl = new LimelightTurretController();
    }

    public void setAlliance(boolean isRed) { red = isRed; ctrl.setAlliance(isRed); }
    public void setStart(double xMm, double yMm, double hRad) { ctrl.setStart(xMm, yMm, hRad); }
    public void reset() { ctrl.reset(); }

    public void setRpm(double rpm) { spinRpm = rpm; }
    public void setFiring(boolean on) { firing = on; }

    /** ★ タレット起動/停止。ON切替時にctrl.reset()でジャンプ無しで開始 */
    public void setTurretEnabled(boolean on) {
        if (on && !turretEnabled) ctrl.reset();
        turretEnabled = on;
    }
    public boolean isTurretEnabled() { return turretEnabled; }

    /** 1フレーム更新。poseはスタート原点相対 mm / rad */
    public void tick(double xMm, double yMm, double hRad, double dt) {
        // ---- Shooter + Squeeze（常時・連動） ----
        if (spinRpm > 0.0) {
            shooter.setTargetRpm(spinRpm);
            shooter.update();                         // 立上げも維持も Shooter の制御（HiveTeleOp と同じ）
        } else {
            shooter.setTargetRpm(0.0);
            shooter.update();
        }

        if (firing) squeezer.start(); else squeezer.stop();
        intake.setPower(firing ? 1.0 : 0.0);
        support.setPosition(SUPPORT_POS);

        // ---- Turret（有効時のみ） ----
        if (turretEnabled) {
            ctrl.setPose(xMm, yMm, hRad);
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

            double angle = LimelightTurretController.ticksToRad(turret.getCurrentPosition());
            double power = ctrl.update(angle, dt);
            turret.setPower(TURRET_POWER_SIGN * power);
        } else {
            turret.setPower(0.0);   // ★ 保持（壁衝突防止）
            totalTags = 0; acceptedTags = 0; firstId = -1;
        }
    }

    public boolean isAimed()  { return turretEnabled && ctrl.isReady(); }
    public boolean isSpun()   { return spinRpm > 0 && Math.abs(shooter.getCurrentRpm() - spinRpm) < RPM_TOL; }
    public boolean isLocked() { return ctrl.isLocked(); }
    public double getRpm()        { return shooter.getCurrentRpm(); }
    public double getTargetRpm()  { return spinRpm; }
    public double getTurretDeg()  { return Math.toDegrees(LimelightTurretController.ticksToRad(turret.getCurrentPosition())); }
    public LimelightTurretController.Mode getMode() { return ctrl.getMode(); }
    public double getDistance()   { return ctrl.getDistance(); }
    public double getSetpointDeg(){ return Math.toDegrees(ctrl.getSetpoint()); }
    public double getErrorDeg()   { return Math.toDegrees(ctrl.getError()); }
    public int getTotalTags()     { return totalTags; }
    public int getAcceptedTags()  { return acceptedTags; }
    public int getFirstId()       { return firstId; }

    public void stop() {
        turret.setPower(0);
        shooter.setPower(0);
        squeezer.stop();
        intake.setPower(0);
        limelight.stop();
    }
}