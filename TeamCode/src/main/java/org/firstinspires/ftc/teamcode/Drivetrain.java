package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Drivetrain — mecanum + goBILDA Pinpoint (高速化版)
 *
 * 変更履歴:
 *  - 2026/12/15: VEL_FRACTION 0.40→0.75, ACCEL_TIME 短縮, COMBINED_DERATE 緩和で約1.8倍速。
 *  - driveTo: 並進・回転プロファイルを時間同期し、滑らかに曲がりながら移動。
 *  - Pinpoint pod オフセット: キャリブレーション同定値に確定。
 *  - spinBy の位置巻き戻しは SPIN_RESTORE_XY=false で無効化。
 *
 * 注意: このコードは実機未実行。コンパイル・動作は要確認。
 *       速度を上げると電圧低下・スリップで精度が落ちる。段階的に上げて実機確認せよ。
 */
public class Drivetrain {

    private final DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private final GoBildaPinpointDriver odo;
    private final VoltageSensor voltageSensor;
    private final LinearOpMode opMode;
    private final Telemetry telemetry;

    private double poseX, poseY, poseHeadingDeg;

    // ================= Pinpoint 設定 =================
    public static double POD_X_OFFSET_MM = 99.95;
    public static double POD_Y_OFFSET_MM = -150.50;
    public static final boolean X_POD_REVERSED = false;
    public static final boolean Y_POD_REVERSED = true;
    public static final double ENCODER_TICKS_PER_MM = 19.61;

    public static boolean SPIN_RESTORE_XY = false;

    // ================= フィードフォワード =================
    public static double KV_F = 0.0120, KS_F = 0.069;
    public static double KV_L = 0.0166, KS_L = 0.111;
    public static double KV_W = 0.0021, KS_W = 0.105;
    public static double NOMINAL_VOLTAGE = 12.88;

    // ================= プロファイル（★高速化★） =================
    public static double VEL_FRACTION = 0.75;      // was 0.40 → 約1.875倍速
    public static double ACCEL_TIME = 0.45;        // was 0.85 → 加速を鋭く
    public static double TURN_ACCEL_TIME = 0.40;   // was 0.70 → 回転加速を鋭く
    public static double COMBINED_DERATE = 0.92;   // was 0.85 → 同時移動時の低下を緩和

    // ================= フィードバック =================
    public static double POS_KP = 0.085;
    public static double POS_KD = 0.018;
    public static double HDG_KP = 1.0 / 45.0;
    public static double HDG_KD = 0.003;
    public static double VEL_FILTER = 0.3;

    // ================= 終端処理 =================
    public static double I_POS_KI = 0.35;
    public static double I_POS_MAX = 0.25;
    public static double I_HDG_KI = 0.12;
    public static double I_HDG_MAX = 0.20;
    public static double STUCK_SPEED_IN = 3.0;
    public static double STUCK_RATE_DEG = 15.0;
    public static double SETTLE_SPEED_IN = 1.5;
    public static double SETTLE_RATE_DEG = 8.0;
    public static double SETTLE_TIME = 0.08;
    public static double DEFAULT_POS_TOL_IN = 1.0;
    public static double DEFAULT_HEAD_TOL_DEG = 2.0;
    public static double POS_KICK_FRAC = 0.5;

    // ================= 超信地旋回（★高速化★） =================
    public static double SPIN_VEL_FRACTION = 0.80; // was 0.55
    public static double SPIN_ACCEL_TIME = 0.30;   // was 0.5
    public static double SPIN_TOL_DEG = 2.0;
    public static double SPIN_TIMEOUT_SEC = 3.0;

    public static final double DRIVE_TIMEOUT_SEC = 10;

    // ================= デバッグ出力 =================
    public double dbgDist, dbgHead, dbgF, dbgL, dbgTn, dbgProfileT;

    public Drivetrain(HardwareMap hardwareMap, LinearOpMode opMode, Telemetry telemetry) {
        this.opMode = opMode;
        this.telemetry = telemetry;

        frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor");
        frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        backRightMotor = hardwareMap.dcMotor.get("backRightMotor");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        applyPodOffsets(POD_X_OFFSET_MM, POD_Y_OFFSET_MM);
        odo.setEncoderResolution(ENCODER_TICKS_PER_MM, DistanceUnit.MM);
        odo.setEncoderDirections(
                X_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                Y_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();
        opMode.sleep(300);
        updatePose();
    }

    public void applyPodOffsets(double xMm, double yMm) {
        POD_X_OFFSET_MM = xMm;
        POD_Y_OFFSET_MM = yMm;
        odo.setOffsets(xMm, yMm, DistanceUnit.MM);
    }

    public double getPodXOffsetMm() { return POD_X_OFFSET_MM; }
    public double getPodYOffsetMm() { return POD_Y_OFFSET_MM; }

    public boolean driveTo(double targetX, double targetY, double targetHeadingDeg) {
        return driveTo(targetX, targetY, targetHeadingDeg, DEFAULT_POS_TOL_IN, DEFAULT_HEAD_TOL_DEG);
    }

    public boolean driveTo(double targetX, double targetY, double targetHeadingDeg,
                           double posTolIn, double headTolDeg) {
        final double voltScale = clamp(NOMINAL_VOLTAGE / Math.max(getVoltage(), 1.0), 0.8, 1.4);

        final double[] start = readPose();
        final double startX = start[0], startY = start[1], startH = start[2];

        final double D = Math.hypot(targetX - startX, targetY - startY);
        final double ux = D > 1e-6 ? (targetX - startX) / D : 0;
        final double uy = D > 1e-6 ? (targetY - startY) / D : 0;

        final double dH = shortestAngleDifference(startH, targetHeadingDeg);
        final double absDH = Math.abs(dH);
        final double hSign = Math.signum(dH);

        final boolean combined = (D > 1e-3) && (absDH > 1e-3);
        final double derate = combined ? COMBINED_DERATE : 1.0;

        double vMax = 1, aMax = 1;
        if (D > 1e-6) {
            double hMid = Math.toRadians(startH + dH * 0.5);
            double uF = ux * Math.cos(hMid) + uy * Math.sin(hMid);
            double uL = -ux * Math.sin(hMid) + uy * Math.cos(hMid);
            double denom = Math.abs(uF) * KV_F + Math.abs(uL) * KV_L;
            vMax = (VEL_FRACTION * derate) / Math.max(denom, 1e-6);
            aMax = vMax / ACCEL_TIME;
        }

        final double wMax = (VEL_FRACTION * derate) / KV_W;
        final double wAcc = wMax / TURN_ACCEL_TIME;

        final double Tt = profileDuration(D, vMax, aMax);
        final double Tr = profileDuration(absDH, wMax, wAcc);
        final double T = Math.max(Tt, Tr);
        final double tScaleT = (T > 1e-9 && Tt > 1e-9) ? Tt / T : 1.0;
        final double tScaleR = (T > 1e-9 && Tr > 1e-9) ? Tr / T : 1.0;

        ElapsedTime timer = new ElapsedTime();
        ElapsedTime dtTimer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();

        double lastX = startX, lastY = startY, lastH = startH;
        double vx = 0, vy = 0, w = 0;
        double iF = 0, iL = 0, iW = 0;

        while (opMode.opModeIsActive() && timer.seconds() < DRIVE_TIMEOUT_SEC) {
            double dt = Math.max(dtTimer.seconds(), 1e-3);
            dtTimer.reset();
            double t = timer.seconds();

            final double[] pose = readPose();
            final double poseX = pose[0], poseY = pose[1], poseHeadingDeg = pose[2];

            double hRad = Math.toRadians(poseHeadingDeg);
            double c = Math.cos(hRad), s = Math.sin(hRad);

            vx = (1 - VEL_FILTER) * vx + VEL_FILTER * (poseX - lastX) / dt;
            vy = (1 - VEL_FILTER) * vy + VEL_FILTER * (poseY - lastY) / dt;
            w  = (1 - VEL_FILTER) * w  + VEL_FILTER * shortestAngleDifference(lastH, poseHeadingDeg) / dt;
            lastX = poseX; lastY = poseY; lastH = poseHeadingDeg;

            double[] pr = trapezoid(D, vMax, aMax, t * tScaleT);
            double[] hr = trapezoid(absDH, wMax, wAcc, t * tScaleR);

            double refX = startX + ux * pr[0];
            double refY = startY + uy * pr[0];
            double refVx = ux * pr[1] * tScaleT;
            double refVy = uy * pr[1] * tScaleT;
            double refSpeed = pr[1] * tScaleT;

            double refH = startH + hSign * hr[0];
            double refW = hSign * hr[1] * tScaleR;
            double refWSpeed = hr[1] * tScaleR;

            double ksP = pr[2] < 0 ? 0 : 1;
            double ksW = hr[2] < 0 ? 0 : 1;

            double dist = Math.hypot(targetX - poseX, targetY - poseY);
            double headErr = shortestAngleDifference(poseHeadingDeg, targetHeadingDeg);
            boolean posOk = dist < posTolIn;
            boolean headOk = Math.abs(headErr) < headTolDeg;
            double speed = Math.hypot(vx, vy);
            boolean slow = speed < SETTLE_SPEED_IN && Math.abs(w) < SETTLE_RATE_DEG;

            if (!(posOk && headOk && slow)) {
                settleTimer.reset();
            } else if (settleTimer.seconds() > SETTLE_TIME) {
                stop();
                dbgDist = dist; dbgHead = headErr;
                return true;
            }

            double refVf = refVx * c + refVy * s;
            double refVl = -refVx * s + refVy * c;
            double ffF = 0, ffL = 0;
            if (refSpeed > 1e-6) {
                ffF = ksP * KS_F * (refVf / refSpeed) + KV_F * refVf;
                ffL = ksP * KS_L * (refVl / refSpeed) + KV_L * refVl;
            }

            double fbX = POS_KP * (refX - poseX) + POS_KD * (refVx - vx);
            double fbY = POS_KP * (refY - poseY) + POS_KD * (refVy - vy);

            double f = ffF * voltScale + (fbX * c + fbY * s);
            double l = ffL * voltScale + (-fbX * s + fbY * c);

            double ffW = refWSpeed > 1e-6 ? hSign * KS_W * ksW + KV_W * refW : 0;
            double tn = ffW * voltScale
                    + HDG_KP * shortestAngleDifference(poseHeadingDeg, refH)
                    + HDG_KD * (refW - w);

            boolean profileDone = pr[0] >= D - 1e-6 && hr[0] >= absDH - 1e-6;
            if (profileDone) {
                double ex = targetX - poseX, ey = targetY - poseY;
                double errF = ex * c + ey * s;
                double errL = -ex * s + ey * c;

                if (posOk) {
                    f = 0; l = 0; iF = 0; iL = 0;
                } else {
                    if (speed < STUCK_SPEED_IN) {
                        iF = clamp(iF + I_POS_KI * errF * dt, -I_POS_MAX, I_POS_MAX);
                        iL = clamp(iL + I_POS_KI * errL * dt, -I_POS_MAX, I_POS_MAX);
                    }
                    double kickF = Math.abs(errF) > posTolIn ? Math.signum(errF) * KS_F * POS_KICK_FRAC : 0;
                    double kickL = Math.abs(errL) > posTolIn ? Math.signum(errL) * KS_L * POS_KICK_FRAC : 0;
                    f = errF * POS_KP + iF + kickF;
                    l = errL * POS_KP + iL + kickL;
                }

                if (headOk) {
                    tn = 0; iW = 0;
                } else {
                    if (Math.abs(w) < STUCK_RATE_DEG) {
                        iW = clamp(iW + I_HDG_KI * headErr * dt, -I_HDG_MAX, I_HDG_MAX);
                    }
                    double kickW = Math.abs(headErr) > headTolDeg ? Math.signum(headErr) * KS_W * 0.7 : 0;
                    tn += iW + kickW;
                }
            }

            double fl = f - l - tn, fr = f + l + tn, bl = f + l - tn, br = f - l + tn;
            double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br)));
            double scale = max > 1.0 ? 1.0 / max : 1.0;
            setWheelPowers(fl * scale, fr * scale, bl * scale, br * scale);

            dbgDist = dist; dbgHead = headErr;
            dbgF = f; dbgL = l; dbgTn = tn; dbgProfileT = T;
        }

        stop();
        return false;
    }

    public boolean spinBy(double deltaDeg) {
        return spinBy(deltaDeg, SPIN_TOL_DEG);
    }

    public boolean spinTo(double targetDeg) {
        return spinBy(shortestAngleDifference(readPose()[2], targetDeg), SPIN_TOL_DEG);
    }

    public boolean spinBy(double deltaDeg, double tolDeg) {
        final double absD = Math.abs(deltaDeg);
        if (absD < tolDeg) return true;

        final double[] start = readPose();
        final double spinStartX = start[0];
        final double spinStartY = start[1];

        final double sign = Math.signum(deltaDeg);
        final double voltScale = clamp(NOMINAL_VOLTAGE / Math.max(getVoltage(), 1.0), 0.8, 1.4);
        final double wMax = SPIN_VEL_FRACTION / KV_W;
        final double wAcc = wMax / SPIN_ACCEL_TIME;

        double lastH = start[2];
        double turned = 0;
        double w = 0, iW = 0;

        ElapsedTime timer = new ElapsedTime();
        ElapsedTime dtTimer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();

        while (opMode.opModeIsActive() && timer.seconds() < SPIN_TIMEOUT_SEC) {
            double dt = Math.max(dtTimer.seconds(), 1e-3);
            dtTimer.reset();
            double t = timer.seconds();

            final double poseHeadingDeg = readPose()[2];
            double dh = shortestAngleDifference(lastH, poseHeadingDeg);
            turned += dh;
            lastH = poseHeadingDeg;
            w = (1 - VEL_FILTER) * w + VEL_FILTER * dh / dt;

            double[] hr = trapezoid(absD, wMax, wAcc, t);
            double refAngle = sign * hr[0];
            double refW = sign * hr[1];
            double err = deltaDeg - turned;

            boolean inTol = Math.abs(err) < tolDeg;
            boolean slow = Math.abs(w) < SETTLE_RATE_DEG;

            if (!(inTol && slow)) {
                settleTimer.reset();
            } else if (settleTimer.seconds() > SETTLE_TIME) {
                break;
            }

            double ksScale = hr[2] < 0 ? 0 : 1;
            double ff = hr[1] > 1e-6 ? sign * KS_W * ksScale + KV_W * refW : 0;
            double tn = ff * voltScale
                    + HDG_KP * (refAngle - turned)
                    + HDG_KD * (refW - w);

            boolean profileDone = hr[0] >= absD - 1e-6;
            if (profileDone) {
                if (inTol) {
                    tn = 0; iW = 0;
                } else {
                    double frictionKick = Math.signum(err) * KS_W * 0.7;
                    if (Math.abs(w) < STUCK_RATE_DEG) {
                        iW = clamp(iW + I_HDG_KI * err * dt, -I_HDG_MAX, I_HDG_MAX);
                    }
                    tn += iW + frictionKick;
                }
            }

            setRobotPower(0, 0, tn);
        }

        stop();

        if (SPIN_RESTORE_XY) {
            synchronized (this) {
                updatePose();
                odo.setPosition(new Pose2D(DistanceUnit.INCH, spinStartX, spinStartY,
                        AngleUnit.DEGREES, poseHeadingDeg));
            }
            opMode.sleep(50);
            updatePose();
        }

        return true;
    }

    private static double[] trapezoid(double D, double vMax, double aMax, double t) {
        if (D < 1e-9 || t <= 0) return new double[]{0, 0, 0};
        double tAcc = vMax / aMax;
        double dAcc = 0.5 * aMax * tAcc * tAcc;
        double vPeak = vMax, tCruise;
        if (2 * dAcc > D) {
            vPeak = Math.sqrt(D * aMax);
            tAcc = vPeak / aMax;
            dAcc = D / 2;
            tCruise = 0;
        } else {
            tCruise = (D - 2 * dAcc) / vMax;
        }
        double total = 2 * tAcc + tCruise;
        if (t < tAcc) return new double[]{0.5 * aMax * t * t, aMax * t, 1};
        if (t < tAcc + tCruise) return new double[]{dAcc + vPeak * (t - tAcc), vPeak, 0};
        if (t < total) {
            double td = total - t;
            return new double[]{D - 0.5 * aMax * td * td, aMax * td, -1};
        }
        return new double[]{D, 0, 0};
    }

    private static double profileDuration(double D, double vMax, double aMax) {
        if (D < 1e-9) return 0;
        double tAcc = vMax / aMax;
        double dAcc = 0.5 * aMax * tAcc * tAcc;
        if (2 * dAcc > D) {
            double vPeak = Math.sqrt(D * aMax);
            return 2 * vPeak / aMax;
        }
        return 2 * tAcc + (D - 2 * dAcc) / vMax;
    }

    public synchronized void updatePose() {
        odo.update();
        Pose2D p = odo.getPosition();
        poseX = p.getX(DistanceUnit.INCH);
        poseY = p.getY(DistanceUnit.INCH);
        poseHeadingDeg = p.getHeading(AngleUnit.DEGREES);
    }

    /** 1回の読み取りで得た {X, Y, 向き}。返した後に別スレッドが更新しても変わらない */
    private synchronized double[] readPose() {
        updatePose();
        return new double[]{poseX, poseY, poseHeadingDeg};
    }

    public synchronized double getX() { updatePose(); return poseX; }
    public synchronized double getY() { updatePose(); return poseY; }
    public synchronized double getHeading() { updatePose(); return poseHeadingDeg; }
    public double getVoltage() { return voltageSensor.getVoltage(); }

    public void setRobotPower(double f, double l, double t) {
        double fl = f - l - t, fr = f + l + t, bl = f + l - t, br = f - l + t;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        setWheelPowers(fl / max, fr / max, bl / max, br / max);
    }

    public void stop() { setWheelPowers(0, 0, 0, 0); }

    public static double shortestAngleDifference(double fromAngle, double toAngle) {
        double diff = Math.toRadians(toAngle - fromAngle);
        return Math.toDegrees(Math.atan2(Math.sin(diff), Math.cos(diff)));
    }

    private void setWheelPowers(double fl, double fr, double bl, double br) {
        frontLeftMotor.setPower(clamp(fl, -1, 1));
        frontRightMotor.setPower(clamp(fr, -1, 1));
        backLeftMotor.setPower(clamp(bl, -1, 1));
        backRightMotor.setPower(clamp(br, -1, 1));
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}