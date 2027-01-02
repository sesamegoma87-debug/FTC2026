package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 呼ぶ側。経路と発射タイミングだけ。
 * タレットは (6,0,0) 到達までOFF（壁衝突防止）、到達後ON。
 */
@Autonomous(name = "BIOBUZZ_HiveAutoV2", group = "Auto")
public class HiveAutoV2 extends LinearOpMode {

    static final double SHOOT_RPM      = 300.0;  // ★ 300
    static final int    BALLS_PER_SHOT = 4;
    static final double FIRE_SEC       = 0.6;
    static final double GAP_SEC        = 0.0
            ;   // ★ 短縮
    static final double AIM_TIMEOUT    = 6.0;
    static final boolean REQUIRE_SPUN = false;  // ★ false=RPM待ち無し（照準だけで発射）

    // スタート姿勢（フィールド・Planner値。実測違えばこの3つだけ直す）
    static final double START_X_IN  = -14.5;
    static final double START_Y_IN  = -61.5;
    static final double START_H_DEG = 90.0;
    static final double MM_PER_IN   = 25.4;

    private Drivetrain drive;
    private HiveShotSystem shot;
    private volatile boolean tickerRunning = false;
    private Thread tickerThread;
    private boolean red = true;

    @Override
    public void runOpMode() {
        drive = new Drivetrain(hardwareMap, this, telemetry);
        shot  = new HiveShotSystem(hardwareMap);

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.a) red = true;
            if (gamepad1.b) red = false;
            telemetry.addData("アライアンス", red ? "赤(A)" : "青(B)");
            telemetry.addData("RPM / 発射", "%.0f / %d発×2", SHOOT_RPM, BALLS_PER_SHOT);
            telemetry.addData("turret [deg] (≈-90なら正常)", "%.1f", shot.getTurretDeg());
            telemetry.addData("注意", "タレットは6in前進後に起動");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        shot.setAlliance(red);
        shot.setStart(START_X_IN * MM_PER_IN, START_Y_IN * MM_PER_IN, Math.toRadians(START_H_DEG));
        shot.reset();
        // タレットはOFFのまま（既定）

        waitForStart();
        if (isStopRequested()) return;

        shot.setRpm(SHOOT_RPM);   // shooter+squeezeはSTARTから回転
        startTicker();

        // ================= 経路 + 発射 =================
        drive.driveTo(6, 0, 0);           // 1: 6in前進（タレットはまだOFF）
        shot.setTurretEnabled(true);      // ★ ここでタレットON
        fireSequence("SHOT 1");

        drive.driveTo(38, 40, 90);        // 2
        drive.driveTo(107.5, 19, 180);    // 3
        fireSequence("SHOT 2");

        drive.spinBy(180);                // 4
        drive.driveTo(117, 9.5, 0);       // 5
        // ==============================================

        stopTicker();
        shot.stop();
        drive.stop();
        telemetry.addData("Phase", "DONE");
        telemetry.update();
        while (opModeIsActive()) { telemetry.update(); sleep(50); }
    }

    private void fireSequence(String label) {
        ElapsedTime aim = new ElapsedTime();
        boolean ready = shot.isAimed() && (!REQUIRE_SPUN || shot.isSpun());
        while (opModeIsActive() && aim.seconds() < AIM_TIMEOUT && !ready) {
            ready = shot.isAimed() && (!REQUIRE_SPUN || shot.isSpun());
            telemetry.addData("Phase", label + " AIM");
            telemetry.addData("aimed / spun", "%s / %s", shot.isAimed(), shot.isSpun());
            telemetry.addData("mode / dist", "%s / %.2f", shot.getMode(), shot.getDistance());
            telemetry.addData("tags 全/自軍", "%d / %d", shot.getTotalTags(), shot.getAcceptedTags());
            telemetry.addData("error [deg]", "%.1f", shot.getErrorDeg());
            telemetry.update();
            sleep(20);
        }
        for (int i = 0; i < BALLS_PER_SHOT && opModeIsActive(); i++) {
            shot.setFiring(true);
            sleepMs(FIRE_SEC * 1000.0);
            shot.setFiring(false);
            sleepMs(GAP_SEC * 1000.0);
        }
    }

    private void startTicker() {
        tickerRunning = true;
        tickerThread = new Thread(() -> {
            ElapsedTime timer = new ElapsedTime();
            while (tickerRunning && opModeIsActive()) {
                double dt = clamp(timer.seconds(), 0.002, 0.05);
                timer.reset();
                shot.tick(drive.getX() * MM_PER_IN,
                        drive.getY() * MM_PER_IN,
                        Math.toRadians(drive.getHeading()), dt);
                try { Thread.sleep(10); } catch (InterruptedException e) { break; }
            }
        }, "shot-ticker");
        tickerThread.setDaemon(true);
        tickerThread.start();
    }

    private void stopTicker() {
        tickerRunning = false;
        if (tickerThread != null) {
            try { tickerThread.join(500); } catch (InterruptedException e) { /* 無視 */ }
        }
    }

    private void sleepMs(double ms) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < ms / 1000.0) sleep(10);
    }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}