package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.ArrayList;
import java.util.List;

/**
 * HIVEを2回倒して駐車するオート（実機では未確認）
 *
 *  1 手持ち4個を撃つ（1回目）  2 FLOWERで4個回収  3 上を向いたCELLへ4個撃つ
 *  4 GARDEN（自分側の角）か奥のFLOWERで4個回収  5 上を向いたCELLへ4個撃つ（2回目）  6 LOADING ZONEに駐車
 *
 * 3と5は、タグで見て上を向いている側へ行く。1回目が倒れていなければ、最初の側へ撃ち直す。
 * 座標はフィールド座標（プランナーと同じ: 原点=コート中央, +X=青側, +Y=観客席の反対側, 左回り+）で、赤の値。
 * 青は180°回転なので、ロボットから見た動きは赤と同じ。
 *
 * INITで: A=赤 B=青 / X=2か所目（角か奥のFLOWER） / 十字左右=どの手順まで走るか / Y=低速 / 十字上下=RPM。毎回、本番の設定に戻る。
 */
@Autonomous(name = "TwoTipParkAuto", group = "Auto")
public class TwoTipParkAuto extends LinearOpMode {

    // ================= 実機で直す値 =================
    // 機体の長さ [in]。基準点（タイヤの中心）から、回収機構を開いた前の端まで / 後ろの端まで。合計が約18
    static final double FRONT_IN = 9.0;
    static final double BACK_IN  = 9.0;

    // 場所は {X, Y, 向き}。壁の内面±70.5in、FLOWERの面±65.6in で計算
    static final double[] START     = {-14.5, -70.5 + BACK_IN, 90};    // 後ろを壁に付ける
    static final double[] SOUTH     = {-14.5, -55.5,  90};             // 観客席側のCELLを撃つ場所（HiveAutoV2 の1か所目）
    static final double[] FLOWER    = {-53.0, -23.4, 180};             // FLOWERの手前
    static final double[] FLOWER_IN = {-64.6 + FRONT_IN, -23.4, 180};  // 回収で進む所。前の端がFLOWERの手前1in
    // 2か所目が角（GARDEN）のとき
    static final double[] GARDEN    = {-57.0, -50.0, -90};             // GARDENの手前
    static final double[] GARDEN_IN = {-60.5, -67.0 + FRONT_IN, -90};  // 回収で進む所。前の端が壁の手前3.5in
    static final double[] NORTH_G   = {-33.5,  50.0, -90};             // 反対側のCELLを撃つ場所
    // 2か所目が奥のFLOWERのとき。撃つときも前をFLOWERへ向けておき、回らずに往復する
    static final double[] REAR      = {-23.4,  53.0,  90};             // 奥のFLOWERの手前
    static final double[] REAR_IN   = {-23.4,  64.6 - FRONT_IN, 90};   // 回収で進む所。前の端がFLOWERの手前1in
    static final double[] NORTH_R   = {-38.0,  55.0,  90};             // 反対側のCELLを撃つ場所

    static final double[] SIDE      = {-46.0, -40.0};                  // 観客席側と反対側の間を行くとき、HIVEの脚をよける通り道
    static final double[] PARK      = {-57.0,  40.0};                  // LOADING ZONEは X -70.1〜-59.1, Y 23.9〜46.6

    static final boolean REAR_FLOWER_DEFAULT = true;   // 2か所目。false=角のGARDEN, true=奥のFLOWER（INITのXで切替）

    static final double COLLECT_SIDE_DEG = 0;     // 回収口の向き。機体の前=0, 左=90, 後ろ=180
    static final double FLOWER_SEC = 2.0;         // FLOWERで止まって回収する秒数
    static final double GARDEN_SEC = 1.5;         // GARDENで止まって回収する秒数
    static final double COLLECT_TAIL_SEC = 0.3;   // 離れ始めてから回収を止めるまで
    static final double CREEP_POWER = 0.25;       // 回収で前へ進む強さ

    static final double SHOOT_RPM  = 1000;        // HiveTeleOp と同じ
    static final double VOLLEY_SEC = 2.4;         // 4個を送り切る秒数（HiveAutoV2 の 0.6秒×4）
    static final double READY_TIMEOUT = 2.0;      // 照準と回転数を待つ上限
    static final double TIP_WAIT = 2.0;           // 撃った後、倒れたかを見る上限。この間ずっと上のタグが見えたら「倒れていない」
    static final double TAG_GONE_SEC = 0.3;       // 上のタグがこの秒数見えなくなったら「倒れた」
    static final double WRONG_SIDE_M = 1.5;       // 口までの距離がこれ以上なら、上のCELLは反対側（正しい側なら約1.1m）

    // オート30秒の配分
    static final double SECOND_LATEST = 18.0;     // これより遅れたら2か所目へ行かずに駐車
    static final double PARK_LEAVE    = 27.5;     // この時刻には撃つのをやめて駐車へ（反対側の撃つ場所から）
    static final double SOUTH_EXTRA   = 2.5;      // SOUTHからは遠いので、この秒数だけ早く駐車へ
    // ================================================

    static final double MM_PER_IN = 25.4;
    static final String[] STEPS = {"1 手持ちを撃つ", "2 FLOWER回収", "3 撃つ", "4 2か所目で回収", "5 撃つ", "6 駐車（本番）"};

    private Drivetrain drive;
    private HiveShotSystem shot;
    private Collector collector;   // Configに collect_motor がなければ null
    private TipWatcher watcher;
    private Thread tickerThread;
    private volatile boolean tickerRunning = false;
    private volatile double collectOffAt = -1;

    private final ElapsedTime clock = new ElapsedTime();
    private final List<String> log = new ArrayList<>();
    private boolean slow = false;
    private boolean rear = REAR_FLOWER_DEFAULT;
    private int lastStep = STEPS.length;
    private double rpm = SHOOT_RPM;
    private double parkLeave = PARK_LEAVE;

    @Override
    public void runOpMode() {
        drive = new Drivetrain(hardwareMap, this, telemetry);
        shot = new HiveShotSystem(hardwareMap);
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        collector = hardwareMap.tryGet(DcMotor.class, "collect_motor") != null ? new Collector(hardwareMap) : null;

        boolean red = selectInInit();
        if (isStopRequested()) return;

        // 青は赤を180°回した位置から始める
        double sign = red ? 1 : -1;
        watcher = new TipWatcher(limelight, red);
        shot.setAlliance(red);
        shot.setStart(sign * START[0] * MM_PER_IN, sign * START[1] * MM_PER_IN,
                Math.toRadians(START[2] + (red ? 0 : 180)));
        shot.reset();

        clock.reset();
        final double normalSpeed = Drivetrain.VEL_FRACTION;
        try {
            if (slow) Drivetrain.VEL_FRACTION = 0.35;
            shot.setRpm(rpm);
            startTicker();
            runSteps();
        } finally {
            Drivetrain.VEL_FRACTION = normalSpeed;   // staticなので、戻さないと次のOpModeに残る
            stopTicker();
            if (collector != null) collector.stop();
            shot.stop();
            drive.stop();
        }
        while (opModeIsActive()) { show("終了"); sleep(50); }
    }

    private void runSteps() {
        // 1回目。6in進んでからタレットを動かす（壁に当てない）
        drive(SOUTH, 0);
        shot.setTurretEnabled(true);
        volley("1回目", true);
        mark("1 撃つ");
        if (lastStep < 2) return;

        if (collector == null) { park(); return; }   // 回収できないので、駐車だけする

        // FLOWER
        drive(FLOWER, COLLECT_SIDE_DEG);
        collectAt(FLOWER_IN, FLOWER_SEC);
        mark("2 FLOWER");
        if (lastStep < 3) return;
        shootAtUpCell("2回目");
        mark("3 撃つ");
        if (lastStep < 4) return;

        // 2か所目
        if (!late(SECOND_LATEST)) {
            // まだ一度も倒れていなければ、撃つ場所に近い角へ行く（奥からだと駐車に間に合わない）
            boolean far = rear && !watcher.isSouthUp();
            if (far && START[1] + drive.getX() < 0) goTo(NORTH_R);   // 観客席側にいるときは、HIVEの脚をよけて奥へ
            drive(far ? REAR : GARDEN, COLLECT_SIDE_DEG);
            collectAt(far ? REAR_IN : GARDEN_IN, far ? FLOWER_SEC : GARDEN_SEC);
            mark(far ? "4 奥のFLOWER" : "4 GARDEN");
            if (lastStep < 5) return;
            shootAtUpCell("3回目");
            mark("5 撃つ");
            if (lastStep < 6) return;
        } else {
            mark("2か所目は時間切れで省略");
        }
        park();
    }

    private void park() {
        goTo(new double[]{PARK[0], PARK[1], north()[2]});
        mark("6 駐車");
    }

    /** 上を向いているCELLの側へ行って撃つ。着いてから見て違っていたら、反対側へ回る */
    private void shootAtUpCell(String label) {
        boolean south = watcher.isSouthUp();
        goShoot(south);
        waitReady(label);
        if (shot.getDistance() > WRONG_SIDE_M && !late(PARK_LEAVE - 7.0)) {
            south = !south;
            watcher.setSouthUp(south);
            goShoot(south);
        }
        volley(label, south && watcher.tips == 0);
    }

    private void goShoot(boolean south) {
        parkLeave = south ? PARK_LEAVE - SOUTH_EXTRA : PARK_LEAVE;
        goTo(south ? SOUTH : north());
    }

    private double[] north() { return rear ? NORTH_R : NORTH_G; }

    /** 4個送る。watchTip なら、倒れたかを見届けてから進む（次に撃つ側が変わるため） */
    private void volley(String label, boolean watchTip) {
        waitReady(label);
        ElapsedTime t = new ElapsedTime();
        shot.setFiring(true);
        while (opModeIsActive() && t.seconds() < VOLLEY_SEC && !late(parkLeave)) { show(label + " 発射"); sleep(10); }
        shot.setFiring(false);
        if (!watchTip) return;

        t.reset();
        while (opModeIsActive() && t.seconds() < TIP_WAIT && !late(parkLeave) && watcher.isSouthUp()) {
            if (watcher.startCellGoneSec() > TAG_GONE_SEC) { watcher.setSouthUp(false); break; }
            show("倒れたか確認");
            sleep(10);
        }
    }

    private void waitReady(String label) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < READY_TIMEOUT && !late(parkLeave)
                && !(shot.isAimed() && shot.isSpun() && shot.getDistance() < WRONG_SIDE_M)) { show(label + " 照準"); sleep(10); }
    }

    /** 回収を回しながらゆっくり進み、その場で回収を続ける。離れ始めてから少しの間も回す */
    private void collectAt(double[] field, double holdSec) {
        collectOffAt = -1;
        collector.start();
        creep(field, COLLECT_SIDE_DEG, 1.2);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < holdSec) { show("回収"); sleep(10); }
        collectOffAt = clock.seconds() + COLLECT_TAIL_SEC;
    }

    // ---------------- 移動 ----------------

    /** 撃つ場所か駐車へ。HIVEの脚に当たる行き方なら、横の通り道を経由する */
    private void goTo(double[] field) {
        double x = START[0] - drive.getY(), y = START[1] + drive.getX();   // いまのフィールド座標（STARTの向き90°が前提）
        boolean crossing = (y < 0) != (field[1] < 0);
        if (crossing && y > 0 && x > -30) drive(north(), 0);   // 奥のFLOWERの前からは、いったん横へ出る
        if (crossing && (x > -40 || field[0] > -30)) drive(new double[]{SIDE[0], SIDE[1], field[2]}, 0);
        drive(field, 0);
    }

    /** フィールド座標（赤）へ、いつもの driveTo で行く */
    private void drive(double[] field, double sideDeg) {
        if (!opModeIsActive()) return;
        show("移動");
        double[] p = toLocal(field, sideDeg);
        drive.driveTo(p[0], p[1], p[2]);
    }

    /** 壁やFLOWERに触れて止まっても、timeoutで先へ進む弱い移動（driveToは最大10秒粘るため使わない） */
    private void creep(double[] field, double sideDeg, double timeout) {
        double[] p = toLocal(field, sideDeg);
        double limit = CREEP_POWER;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < timeout) {
            double h = drive.getHeading(), ex = p[0] - drive.getX(), ey = p[1] - drive.getY();
            double dist = Math.hypot(ex, ey), eh = Drivetrain.shortestAngleDifference(h, p[2]);
            if (dist < 0.5) break;
            double power = Math.min(limit, 0.10 + 0.06 * dist);
            double c = Math.cos(Math.toRadians(h)), s = Math.sin(Math.toRadians(h));
            drive.setRobotPower(power * (ex * c + ey * s) / dist, power * (-ex * s + ey * c) / dist,
                    clamp(Drivetrain.HDG_KP * eh, -0.2, 0.2));
            show("回収 前進");
        }
        drive.stop();
    }

    /** フィールド座標（赤） → スタートを原点にした driveTo の座標 */
    static double[] toLocal(double[] f, double sideDeg) {
        double a = Math.toRadians(START[2]), dx = f[0] - START[0], dy = f[1] - START[1];
        return new double[]{dx * Math.cos(a) + dy * Math.sin(a), -dx * Math.sin(a) + dy * Math.cos(a),
                Drivetrain.shortestAngleDifference(START[2], f[2] - sideDeg)};
    }

    // ---------------- 時間と表示 ----------------

    /** 低速のときは30秒の制限を外す */
    private boolean late(double sec) { return !slow && clock.seconds() > sec; }

    private void mark(String label) {
        log.add(String.format("%s  %.1f秒  (%.1f, %.1f, %.0f)", label, clock.seconds(), drive.getX(), drive.getY(), drive.getHeading()));
    }

    private void show(String phase) {
        telemetry.addData("いま", "%s  %.1f秒", phase, clock.seconds());
        telemetry.addData("倒した回数 / 上のCELL", "%d / %s", watcher.tips, watcher.isSouthUp() ? "最初の側" : "反対側");
        telemetry.addData("照準 / 回転数", "%s %.1f° / %s %.0f", shot.isAimed(), shot.getErrorDeg(), shot.isSpun(), shot.getRpm());
        telemetry.addData("タグ 全/自軍, 距離", "%d / %d, %.2fm", shot.getTotalTags(), shot.getAcceptedTags(), shot.getDistance());
        for (String s : log) telemetry.addLine(s);
        telemetry.update();
    }

    private boolean selectInInit() {
        boolean red = true, pU = true, pD = true, pL = true, pR = true, pY = true, pX = true;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.a) red = true;
            if (gamepad1.b) red = false;
            boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down, l = gamepad1.dpad_left, r = gamepad1.dpad_right, y = gamepad1.y, x = gamepad1.x;
            if (u && !pU) rpm += 50;
            if (d && !pD) rpm -= 50;
            if (l && !pL) lastStep = Math.max(1, lastStep - 1);
            if (r && !pR) lastStep = Math.min(STEPS.length, lastStep + 1);
            if (y && !pY) slow = !slow;
            if (x && !pX) rear = !rear;
            pU = u; pD = d; pL = l; pR = r; pY = y; pX = x;

            boolean match = !slow && lastStep == STEPS.length && collector != null;
            telemetry.addData("設定", match ? "本番" : "★練習用。本番では使わない★");
            telemetry.addData("アライアンス A/B", red ? "赤" : "青");
            telemetry.addData("2か所目 X", rear ? "奥のFLOWER" : "角（GARDEN）");
            telemetry.addData("走る範囲 十字左右", "1 〜 %s", STEPS[lastStep - 1]);
            telemetry.addData("速さ Y", slow ? "低速（30秒の制限なし）" : "通常");
            telemetry.addData("RPM 十字上下", "%.0f", rpm);
            telemetry.addData("turret [deg] (≈-90なら正常)", "%.1f", shot.getTurretDeg());
            if (collector == null) telemetry.addLine("★collect_motor が Config にない。1回目を撃って駐車だけする★");
            telemetry.update();
            idle();
        }
        return red;
    }

    // ---------------- 発射・照準を回し続けるスレッド ----------------

    private void startTicker() {
        tickerRunning = true;
        tickerThread = new Thread(() -> {
            ElapsedTime timer = new ElapsedTime();
            while (tickerRunning && opModeIsActive()) {
                double dt = clamp(timer.seconds(), 0.002, 0.05);
                timer.reset();
                shot.tick(drive.getX() * MM_PER_IN, drive.getY() * MM_PER_IN, Math.toRadians(drive.getHeading()), dt);
                if (shot.isTurretEnabled()) watcher.update();
                if (collectOffAt > 0 && clock.seconds() > collectOffAt) { collectOffAt = -1; collector.stop(); }
                try { Thread.sleep(10); } catch (InterruptedException e) { break; }
            }
        }, "shot-ticker");
        tickerThread.setDaemon(true);
        tickerThread.start();
    }

    private void stopTicker() {
        tickerRunning = false;
        if (tickerThread == null) return;
        try { tickerThread.join(500); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
    }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    /** タグの高さで、どちらのCELLが上かを見る。見えない間は最後に分かった向きのまま */
    private static final class TipWatcher {
        private static final int FRAMES = 5;   // 続けてこの回数見えたら、変わったと決める

        private final Limelight3A limelight;
        private final int farCell, startCell;  // 反対側 / 最初に上を向いている側のタグ番号の先頭
        private LLResult last;
        private int streak = 0;
        private volatile boolean southUp = true;
        private volatile long startHighNanos = 0;   // 最初の側が上だと最後に見えた時刻
        volatile int tips = 0;

        TipWatcher(Limelight3A limelight, boolean red) {
            this.limelight = limelight;
            farCell = red ? LimelightTurretController.RED_CELL_A : LimelightTurretController.BLUE_CELL_A;
            startCell = red ? LimelightTurretController.RED_CELL_B : LimelightTurretController.BLUE_CELL_B;
        }

        /** 最初に上を向いていた側（赤は観客席側）が、今も上か */
        boolean isSouthUp() { return southUp; }

        void setSouthUp(boolean up) {
            if (up != southUp) tips++;
            southUp = up;
            streak = 0;
        }

        /** 最初の側が上に見えなくなってからの秒数 */
        double startCellGoneSec() { return (System.nanoTime() - startHighNanos) / 1e9; }

        void update() {
            LLResult r = limelight.getLatestResult();
            if (r == null || r == last || !r.isValid() || r.getStaleness() > 200) return;
            last = r;
            double startZ = 0, farZ = 0;
            int startN = 0, farN = 0;
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                Pose3D p = f.getTargetPoseRobotSpace();
                if (p == null) continue;
                int id = f.getFiducialId();
                if (id >= startCell && id < startCell + LimelightTurretController.TAGS_PER_CELL) { startZ += p.getPosition().z; startN++; }
                else if (id >= farCell && id < farCell + LimelightTurretController.TAGS_PER_CELL) { farZ += p.getPosition().z; farN++; }
            }
            // 正なら最初の側が上。判定の高さは LimelightTurretController と同じ
            double diff;
            if (startN > 0 && farN > 0) {
                diff = startZ / startN - farZ / farN;
                if (Math.abs(diff) < LimelightTurretController.PAIR_DIFF_M) return;
            } else if (startN + farN > 0) {
                diff = startN > 0 ? startZ / startN - LimelightTurretController.UP_HEIGHT_M
                        : LimelightTurretController.UP_HEIGHT_M - farZ / farN;
                if (Math.abs(diff) < LimelightTurretController.HEIGHT_DEAD_M) return;
            } else return;

            if (diff > 0) startHighNanos = System.nanoTime();
            if ((diff > 0) == southUp) { streak = 0; return; }
            if (++streak < FRAMES) return;
            setSouthUp(!southUp);
        }
    }
}
 