package org.firstinspires.ftc.teamcode;

/**
 * オドメトリで HIVE を追い続け、Limelight の AprilTag でずれを直すタレット制御（計算だけのクラス）
 * 単位: 距離 mm（Limelight だけ m）、角度 rad、時間 s。角度は左回り(CCW)が +。0 = ロボット正面。
 * スタート = 右90° = -90°。可動範囲 = 左20°(+20) 〜 右450°(-450)（マルチターン許容）。
 */
public final class LimelightTurretController {

    // ================= エンコーダ =================
    public static final double TURRET_TICKS_PER_REV = 1232.0;
    public static final double INIT_RAD = Math.toRadians(-90.0);  // ★ 右90スタート

    // ================= 可動範囲（CCW+換算） =================
    public static final double MIN_RAD = Math.toRadians(-450.0);  // ★ 右450限界
    public static final double MAX_RAD = Math.toRadians(40.0);    // ★ 左20限界
    public static final double EDGE_DEAD_RAD = Math.toRadians(1.5);
    public static final double EDGE_HYST_RAD = Math.toRadians(10.0);
    public static final double EDGE_WAIT_SEC = 0.5;
    public static final double EDGE_RATE_RAD = Math.toRadians(15.0);

    // ================= タレット回転中心 =================
    public static final double PIVOT_FWD_MM  = -103.3;
    public static final double PIVOT_LEFT_MM = 0.0;

    // ================= HIVE =================
    public static final double HIVE_X_MM     = -323.6;
    public static final double MOUTH_UP_MM   = 399.3;
    public static final double TAG_UP_MM     = 327.4;
    public static final double TAG_DOWN_MM   = 289.3;
    public static final double TAG_UP_Z_MM   = 1261.6;
    public static final double TAG_DOWN_Z_MM = 905.5;

    // ================= タグ =================
    public static final int    RED_CELL_A   = 30;
    public static final int    RED_CELL_B   = 34;
    public static final int    BLUE_CELL_A  = 38;
    public static final int    BLUE_CELL_B  = 42;
    public static final int    TAGS_PER_CELL = 4;
    public static final double UP_HEIGHT_M   = 1.084;
    public static final double HEIGHT_DEAD_M = 0.06;
    public static final double PAIR_DIFF_M   = 0.10;
    public static final int    CONFIRM_FRAMES = 3;
    public static final double LL_Y_SIGN = -1.0;

    // ================= Limelight 補正 =================
    public static final double FIX_SIDE  = 0.20;
    public static final double FIX_RANGE = 0.05;
    public static final double FIX_PART  = 0.25;
    public static final double JUMP_MM   = 400.0;
    public static final int    JUMP_FRAMES = 5;
    public static final double SEEN_SEC  = 0.1;

    // ================= 見えるはずなのに見えない =================
    public static final double EXPECT_MIN_MM = 1300.0, EXPECT_MAX_MM = 3000.0;
    public static final double EXPECT_COS    = 0.5;
    public static final double EXPECT_ERR_RAD  = Math.toRadians(8.0);
    public static final double EXPECT_RATE_RAD = Math.toRadians(60.0);
    public static final double ABSENT_SEC    = 0.8;
    public static final double SEARCH_RAD_S  = Math.toRadians(180.0);
    public static final double SEARCH_EDGE_RAD = Math.toRadians(20.0);
    public static final double SEARCH_MAX_SEC = 5.0;

    public static final double READY_RAD = Math.toRadians(3.0);

    // ================= モーター =================
    public static final double FREE_SPEED_RAD = Math.toRadians(783.0); // 要実測
    public static final double TRACK_MAX_POWER  = 0.7;
    public static final double UNWIND_MAX_POWER = 1.0;
    public static final double UNWIND_ENTER_RAD = Math.toRadians(60.0);
    public static final double UNWIND_EXIT_RAD  = Math.toRadians(10.0);
    public static final double KP = 1.2;
    public static final double KI = 0.5;
    public static final double KD = 0.05;
    public static final double I_CLAMP   = 0.1;
    public static final double KS        = 0.08;
    public static final double FADE_RAD  = Math.toRadians(1.0);
    public static final double D_FILTER  = 0.8;
    public static final double DEADBAND_RAD = Math.toRadians(0.5);
    public static final double KFF       = 1.0;
    public static final double VEL_FILTER = 0.5;
    public static final double DECEL_RAD_S2 = Math.toRadians(2500.0);
    public static final double LAG_SEC   = 0.08;
    public static final double SLEW_UP   = 12.0;
    public static final double SLEW_DOWN = 60.0;

    public enum Mode { TRACK, ODOMETRY, SEARCH, UNWIND }

    // ================= 状態 =================
    private boolean red = true;
    private int cellA = RED_CELL_A, cellB = RED_CELL_B;
    private int upId = RED_CELL_B;
    private int candidate = -1, streak = 0;

    private double startX = 0.0, startY = 0.0, startH = 0.0;
    private double odoX = 0.0, odoY = 0.0, odoH = 0.0;

    private final double[] sumX = new double[2], sumY = new double[2], sumZ = new double[2];
    private final int[] count = new int[2];
    private boolean hasFrame = false;
    private double frameAge = 0.0, tagHeight = Double.NaN, distance = Double.NaN;

    private static final int HIST = 64;
    private final double[] histT = new double[HIST], histX = new double[HIST], histY = new double[HIST], histA = new double[HIST];
    private int histN = 0;
    private double now = 0.0;

    private double fixX = 0.0, fixY = 0.0;
    private boolean locked = false;
    private int jumpCount = 0;
    private double sinceSeen = 1e9, sinceFrame = 1e9, absent = 0.0;

    private boolean started = false, searching = false, gaveUp = false, unwinding = false;
    private double searchTime = 0.0, searchPos = 0.0, edgeWait = 0.0;
    private int searchDir = 1;

    private Mode mode = Mode.ODOMETRY;
    private boolean ready = false;
    private double lastPx, lastPy, lastH, heading, vx, vy, w, lastAngle, turretW;
    private double setpoint = 0.0;
    private double error, lastError, integral, dFiltered, lastPower;

    public LimelightTurretController() { }

    public void setAlliance(boolean isRed) {
        red = isRed;
        cellA = red ? RED_CELL_A : BLUE_CELL_A;
        cellB = red ? RED_CELL_B : BLUE_CELL_B;
        reset();
    }

    public void setStart(double xMm, double yMm, double h) { startX = xMm; startY = yMm; startH = h; }

    public void setPose(double xMm, double yMm, double h) { odoX = xMm; odoY = yMm; odoH = h; }

    public void reset() {
        upId = cellB; candidate = -1; streak = 0;
        hasFrame = false; tagHeight = Double.NaN; distance = Double.NaN;
        histN = 0; now = 0.0;
        fixX = 0.0; fixY = 0.0; locked = false; jumpCount = 0; sinceSeen = 1e9; absent = 0.0;
        started = false; searching = false; gaveUp = false; unwinding = false; searchTime = 0.0; edgeWait = 0.0;
        mode = Mode.ODOMETRY;
        integral = 0.0; dFiltered = 0.0; lastPower = 0.0; lastError = 0.0;
    }

    public void beginFrame() {
        for (int k = 0; k < 2; k++) { sumX[k] = 0.0; sumY[k] = 0.0; sumZ[k] = 0.0; count[k] = 0; }
        hasFrame = false;
    }

    public void addTag(int id, double x, double y, double z) {
        int k = -1;
        if (id >= cellA && id < cellA + TAGS_PER_CELL) k = 0;
        if (id >= cellB && id < cellB + TAGS_PER_CELL) k = 1;
        if (k < 0) return;
        sumX[k] += x; sumY[k] += y; sumZ[k] += z; count[k]++;
    }

    public void endFrame(double ageSec) {
        frameAge = ageSec;
        sinceFrame = 0.0;
        hasFrame = count[0] + count[1] > 0;
    }

    public double update(double turretAngle, double dt) {
        dt = clamp(dt, 0.002, 0.05);
        now += dt;

        double fh = startH + odoH, c = Math.cos(fh), s = Math.sin(fh);
        double c0 = Math.cos(startH), s0 = Math.sin(startH);
        double px = startX + c0 * odoX - s0 * odoY + c * PIVOT_FWD_MM - s * PIVOT_LEFT_MM;
        double py = startY + s0 * odoX + c0 * odoY + s * PIVOT_FWD_MM + c * PIVOT_LEFT_MM;
        if (!started) { heading = fh; lastH = fh; lastPx = px; lastPy = py; lastAngle = turretAngle; vx = 0.0; vy = 0.0; w = 0.0; turretW = 0.0; }
        double dh = wrap(fh - lastH);
        heading += dh;
        vx += VEL_FILTER * ((px - lastPx) / dt - vx);
        vy += VEL_FILTER * ((py - lastPy) / dt - vy);
        w  += VEL_FILTER * (dh / dt - w);
        turretW += VEL_FILTER * ((turretAngle - lastAngle) / dt - turretW);
        lastPx = px; lastPy = py; lastH = fh; lastAngle = turretAngle;
        int hi = histN % HIST;
        histT[hi] = now; histX[hi] = px; histY[hi] = py; histA[hi] = heading + turretAngle;
        histN++;

        sinceSeen += dt;
        sinceFrame += dt;
        if (hasFrame) { hasFrame = false; useFrame(); }

        double side = upSide();
        double dx = hiveX() + fixX - px, dy = side * MOUTH_UP_MM + fixY - py;
        double r2 = Math.max(dx * dx + dy * dy, 100.0 * 100.0);
        distance = Math.sqrt(r2) / 1000.0;
        double desired = Math.atan2(dy, dx) - heading;
        double rate = (dy * vx - dx * vy) / r2 - w;

        double tx = hiveX() + fixX - px, ty = side * TAG_UP_MM + fixY - py;
        double flat = Math.hypot(tx, ty), up = TAG_UP_Z_MM - 250.0;
        double facing = (-side * ty * 0.5 + up * 0.866) / Math.hypot(flat, up);
        boolean expect = flat > EXPECT_MIN_MM && flat < EXPECT_MAX_MM && facing > EXPECT_COS
                && Math.abs(wrap(Math.atan2(ty, tx) - heading - turretAngle)) < EXPECT_ERR_RAD && Math.abs(turretW + w) < EXPECT_RATE_RAD;
        if (sinceSeen <= SEEN_SEC) absent = 0.0;
        else if (expect && !searching && sinceFrame < 0.3) absent += dt;
        if (absent > ABSENT_SEC) {
            absent = 0.0;
            if (locked) { upId = upId == cellA ? cellB : cellA; candidate = -1; streak = 0; }
            else if (!gaveUp) { searching = true; searchTime = 0.0; searchPos = turretAngle; searchDir = MAX_RAD - turretAngle < turretAngle - MIN_RAD ? 1 : -1; }
        }

        double prevSetpoint = setpoint;
        if (searching) {
            searchTime += dt;
            if (sinceSeen <= SEEN_SEC || searchTime > SEARCH_MAX_SEC) { searching = false; gaveUp = !locked; setpoint = nearestInRange(desired, turretAngle); }
            else {
                double lo = MIN_RAD, hiLim = MAX_RAD;
                if (hiLim - lo > 2.0 * SEARCH_EDGE_RAD) { lo += SEARCH_EDGE_RAD; hiLim -= SEARCH_EDGE_RAD; }
                if (candidate < 0) searchPos = clamp(searchPos + searchDir * SEARCH_RAD_S * dt, lo, hiLim);
                if (searchPos >= hiLim) searchDir = -1;
                else if (searchPos <= lo) searchDir = 1;
                setpoint = searchPos;
                rate = 0.0;
            }
        } else if (!started) {
            setpoint = nearestInRange(desired, turretAngle);
        } else {
            double cand = setpoint + wrap(desired - setpoint);
            double in = clamp(cand, MIN_RAD, MAX_RAD), over = Math.abs(cand - in);
            if (over < 1e-12) { setpoint = cand; edgeWait = 0.0; }
            else {
                double alt = cand > in ? cand - 2.0 * Math.PI : cand + 2.0 * Math.PI;
                double altIn = clamp(alt, MIN_RAD, MAX_RAD), altOver = Math.abs(alt - altIn);
                if (altOver < 1e-12) {
                    edgeWait = over < EDGE_DEAD_RAD ? 0.0 : edgeWait + dt;
                    boolean leaving = (cand > in ? rate : -rate) > EDGE_RATE_RAD;
                    if (over < EDGE_HYST_RAD && edgeWait < EDGE_WAIT_SEC && !leaving) setpoint = in;
                    else { setpoint = alt; edgeWait = 0.0; }
                } else setpoint = altOver + EDGE_HYST_RAD < over ? altIn : in;
                if (setpoint == in || setpoint == altIn && altOver > 0.0) rate = 0.0;
            }
        }
        started = true;
        error = setpoint - turretAngle;
        double absErr = Math.abs(error);
        if (Math.abs(setpoint - prevSetpoint) > Math.toRadians(20.0)) { lastError = error; dFiltered = 0.0; integral = 0.0; }
        if (!locked && absErr > UNWIND_ENTER_RAD) unwinding = true;
        else if (absErr < UNWIND_EXIT_RAD) unwinding = false;
        if (!locked) unwinding = false;   // ★ lock前は強制OFF
        mode = searching ? Mode.SEARCH : unwinding ? Mode.UNWIND : sinceSeen <= SEEN_SEC ? Mode.TRACK : Mode.ODOMETRY;
        ready = !searching && !unwinding && Math.abs(wrap(desired - turretAngle)) < READY_RAD;
        double maxPower = unwinding ? UNWIND_MAX_POWER : TRACK_MAX_POWER;

        double fb = 0.0;
        if (absErr >= DEADBAND_RAD) {
            if (error * lastError < 0.0) integral = 0.0;
            integral = clamp(integral + error * dt, -I_CLAMP, I_CLAMP);
            double rawD = (error - lastError) / dt;
            dFiltered = D_FILTER * dFiltered + (1.0 - D_FILTER) * rawD;
            double ks = KS * clamp((absErr - DEADBAND_RAD) / FADE_RAD, 0.0, 1.0);
            double cap = Math.min(speedCap(absErr), maxPower);
            fb = clamp(KP * error + KI * integral + KD * dFiltered + Math.signum(error) * ks, -cap, cap);
        } else {
            dFiltered = 0.0;
        }
        lastError = error;
        double power = clamp(KFF * rate / FREE_SPEED_RAD + fb, -maxPower, maxPower);

        double ahead = turretAngle + turretW * LAG_SEC;
        if (power > 0.0)      power = Math.min(power,  speedCap(Math.max(0.0, MAX_RAD - ahead)));
        else if (power < 0.0) power = Math.max(power, -speedCap(Math.max(0.0, ahead - MIN_RAD)));
        double step = (Math.abs(power) > Math.abs(lastPower) ? SLEW_UP : SLEW_DOWN) * dt;
        power = clamp(power, lastPower - step, lastPower + step);
        if ((turretAngle >= MAX_RAD && power > 0.0) || (turretAngle <= MIN_RAD && power < 0.0)) {
            power = 0.0;
            integral = 0.0;
        }
        lastPower = power;
        return power;
    }

    /** 見えたタグから上CELL判断＋位置ずれ補正（早期returnバグ修正済み） */
    private void useFrame() {
        int up = -1;
        if (count[0] > 0 && count[1] > 0) {
            double diff = sumZ[0] / count[0] - sumZ[1] / count[1];
            if (Math.abs(diff) > PAIR_DIFF_M) up = diff > 0.0 ? 0 : 1;
        } else {
            int kk = count[0] > 0 ? 0 : 1;
            double z = sumZ[kk] / count[kk];
            if (z > UP_HEIGHT_M + HEIGHT_DEAD_M) up = kk;
            else if (z < UP_HEIGHT_M - HEIGHT_DEAD_M) up = 1 - kk;
        }
        int upNow = upId == cellA ? 0 : 1;
        int k = count[upNow] > 0 ? upNow : 1 - upNow;
        tagHeight = sumZ[k] / count[k];
        // ★ 修正: 見えたフレームは全て「見えた」扱い（早期returnより前に置く）
        sinceSeen = 0.0;
        gaveUp = false;

        // ★ 修正: return せず、切替は確認完了時のみ。補正は毎フレーム実行
        if (up >= 0 && up != upNow) {
            int id = up == 0 ? cellA : cellB;
            if (id != candidate) { candidate = id; streak = 0; }
            streak++;
            if (streak >= CONFIRM_FRAMES) {
                upId = id;
                upNow = up;
                k = count[upNow] > 0 ? upNow : 1 - upNow;
                candidate = -1; streak = 0;
            }
        } else {
            candidate = -1; streak = 0;
        }

        double t = now - frameAge;
        double a = histAt(histA, t);
        double x = sumX[k] / count[k] * 1000.0, y = LL_Y_SIGN * sumY[k] / count[k] * 1000.0;
        double ox = Math.cos(a) * x - Math.sin(a) * y, oy = Math.sin(a) * x + Math.cos(a) * y;
        double side = upSide();
        double ex = histAt(histX, t) + ox - hiveX() - fixX;
        double ey = histAt(histY, t) + oy - (k == upNow ? side * TAG_UP_MM : -side * TAG_DOWN_MM) - fixY;
        if (!locked || Math.hypot(ex, ey) > JUMP_MM) {
            jumpCount++;
            if (locked && jumpCount < JUMP_FRAMES) return;
            fixX += ex; fixY += ey;
            locked = true;
        } else {
            double r = Math.max(Math.hypot(ox, oy), 1.0), ux = ox / r, uy = oy / r;
            double along = ex * ux + ey * uy, across = ey * ux - ex * uy;
            double g = count[k] >= TAGS_PER_CELL ? 1.0 : FIX_PART;
            fixX += g * (FIX_RANGE * along * ux - FIX_SIDE * across * uy);
            fixY += g * (FIX_RANGE * along * uy + FIX_SIDE * across * ux);
        }
        jumpCount = 0;
    }

    public Mode getMode()        { return mode; }
    public double getSetpoint()  { return setpoint; }
    public double getError()     { return error; }
    public boolean isReady()     { return ready; }
    public int getUpId()         { return upId; }
    public double getTagHeight() { return tagHeight; }
    public double getDistance()  { return distance; }
    public double getFixMm()     { return Math.hypot(fixX, fixY); }
    public boolean isLocked()    { return locked; }

    public static double ticksToRad(double ticks) { return ticks / TURRET_TICKS_PER_REV * 2.0 * Math.PI + INIT_RAD; }

    private double hiveX() { return red ? HIVE_X_MM : -HIVE_X_MM; }
    private double upSide() { return (upId == cellB) == red ? -1.0 : 1.0; }
    private static double speedCap(double room) { return Math.sqrt(2.0 * DECEL_RAD_S2 * room) / FREE_SPEED_RAD; }

    private double histAt(double[] v, double t) {
        int n = Math.min(histN, HIST);
        int newer = (histN - 1) % HIST;
        if (t >= histT[newer]) return v[newer];
        for (int k = 2; k <= n; k++) {
            int i = (histN - k) % HIST;
            if (histT[i] <= t) return v[i] + (v[newer] - v[i]) * (t - histT[i]) / (histT[newer] - histT[i]);
            newer = i;
        }
        return v[newer];
    }

    private static double nearestInRange(double a, double cur) {
        double best = Double.NaN, bestD = Double.MAX_VALUE;
        double edge = MIN_RAD, edgeD = Double.MAX_VALUE;
        for (int k = -3; k <= 3; k++) {
            double cand = wrap(a) + k * 2.0 * Math.PI;
            double in = clamp(cand, MIN_RAD, MAX_RAD);
            double over = Math.abs(cand - in);
            if (over < EDGE_DEAD_RAD) {
                double d = Math.abs(in - cur);
                if (d < bestD) { bestD = d; best = in; }
            } else if (over < edgeD) { edgeD = over; edge = in; }
        }
        return Double.isNaN(best) ? edge : best;
    }

    private static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}