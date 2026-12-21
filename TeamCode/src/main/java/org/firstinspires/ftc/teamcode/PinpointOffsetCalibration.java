package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Pinpoint pod オフセット自動同定 OpMode。
 *
 * 原理: その場で 180° 旋回したときの Pinpoint 報告ドリフト (ΔX, ΔY) から
 *       オフセット誤差 (δx, δy) を逆算する。
 *         ΔX = δx·A + δy·B
 *         ΔY = δx·B − δy·A
 *         A = sinθ1 − sinθ0,  B = cosθ0 − cosθ1
 *       CW/CCW 両方向で平均し、メカナムのスリップ系統誤差を相殺。
 *
 * 使い方:
 *   1. INIT → START。ロボットを広い場所に置く（半径 30cm 以上）。
 *   2. 自動で 4 試行（+180,+180,−180,−180）→ 補正オフセット算出 → 適用 → 検証 2 試行。
 *   3. AFTER ドリフトが ±2mm 以内なら OK。Telemetry の APPLIED X/Y を Drivetrain に書き写す。
 *   4. gamepad1.a で再実行、gamepad1.b で終了。
 *
 * 注意: 実機未実行。コンパイル・動作は要確認。
 *       競技本番の床面・満充電状態で実行すること（摩擦・電圧で残差が変わる）。
 */
@TeleOp(name = "PinpointOffsetCalibration", group = "Calibration")
public class PinpointOffsetCalibration extends LinearOpMode {

    private Drivetrain drive;

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new Drivetrain(hardwareMap, this, telemetry);

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            runCalibrationCycle();

            telemetry.addLine("A: もう一周 / B: 終了");
            telemetry.update();

            while (opModeIsActive() && !gamepad1.a && !gamepad1.b) {
                idle();
            }
            if (gamepad1.b) break;
            // gamepad1.a → 続行
            sleep(300);
        }

        requestOpModeStop();
    }

    private void runCalibrationCycle() throws InterruptedException {
        double xOrig = drive.getPodXOffsetMm();
        double yOrig = drive.getPodYOffsetMm();

        // --- 4 試行で δx, δy を平均 ---
        double sumDx = 0, sumDy = 0;
        int n = 0;

        double[] deltas = {+180, +180, -180, -180};
        for (double d : deltas) {
            double[] res = turnAndMeasure(d, 0.35);
            if (res == null) continue;
            sumDx += res[0];
            sumDy += res[1];
            n++;
            telemetry.addData("trial d=" + d, "dx=%.2f dy=%.2f mm", res[0], res[1]);
            telemetry.update();
            sleep(250);
        }

        if (n == 0) {
            telemetry.addLine("ERROR: 試行失敗");
            telemetry.update();
            return;
        }

        double dxAvg = sumDx / n;
        double dyAvg = sumDy / n;

        double xNew = xOrig - dxAvg;
        double yNew = yOrig - dyAvg;

        telemetry.addData("BEFORE dX/dY [mm]", "%.2f / %.2f", dxAvg, dyAvg);
        telemetry.addData("APPLIED X [mm]", "%.2f", xNew);
        telemetry.addData("APPLIED Y [mm]", "%.2f", yNew);
        telemetry.update();

        // --- 適用 ---
        drive.applyPodOffsets(xNew, yNew);
        sleep(200);

        // --- 検証 2 試行 ---
        double vSumDx = 0, vSumDy = 0;
        int vn = 0;
        double[] vdeltas = {+180, -180};
        for (double d : vdeltas) {
            double[] res = turnAndMeasure(d, 0.35);
            if (res == null) continue;
            vSumDx += res[0];
            vSumDy += res[1];
            vn++;
        }
        if (vn > 0) {
            double vDx = vSumDx / vn;
            double vDy = vSumDy / vn;
            telemetry.addData("AFTER  dX/dY [mm]", "%.2f / %.2f", vDx, vDy);

            double beforeMag = Math.hypot(dxAvg, dyAvg);
            double afterMag = Math.hypot(vDx, vDy);
            if (afterMag < beforeMag) {
                telemetry.addLine("OK: 改善。この値を Drivetrain に書け。");
            } else {
                telemetry.addLine("WARN: 残差悪化。符号規約違いの可能性。");
                telemetry.addLine("→ X/Y どちらかの符号を反転して再試行。");
            }
            if (afterMag < 2.0) {
                telemetry.addLine("残差 ±2mm 以内: 合格。");
            }
        }
        telemetry.update();
    }

    /**
     * その場で deltaDeg だけ旋回し、開始/終了の Pinpoint 報告からオフセット誤差 (δx, δy)[mm] を返す。
     * 戻り値: [δx, δy]。失敗時 null。
     */
    private double[] turnAndMeasure(double deltaDeg, double maxPower) throws InterruptedException {
        drive.updatePose();
        double x0 = drive.getX();
        double y0 = drive.getY();
        double h0 = drive.getHeading();

        double turned = 0, lastH = h0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 8.0) {
            drive.updatePose();
            double h = drive.getHeading();
            turned += Drivetrain.shortestAngleDifference(lastH, h);
            lastH = h;
            double err = deltaDeg - turned;
            if (Math.abs(err) < 0.4) break;
            double p = clamp(0.030 * Math.abs(err) + 0.13, 0.13, maxPower) * Math.signum(err);
            drive.setRobotPower(0, 0, p);
        }
        drive.stop();
        sleep(400);

        drive.updatePose();
        double x1 = drive.getX();
        double y1 = drive.getY();
        double h1 = drive.getHeading();

        double dXmm = (x1 - x0) * 25.4;
        double dYmm = (y1 - y0) * 25.4;

        double th0 = Math.toRadians(h0);
        double th1 = Math.toRadians(h1);
        double A = Math.sin(th1) - Math.sin(th0);
        double B = Math.cos(th0) - Math.cos(th1);
        double den = A * A + B * B;
        if (den < 1e-6) return null;

        double dx = (A * dXmm + B * dYmm) / den;
        double dy = (B * dXmm - A * dYmm) / den;
        return new double[]{dx, dy};
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}