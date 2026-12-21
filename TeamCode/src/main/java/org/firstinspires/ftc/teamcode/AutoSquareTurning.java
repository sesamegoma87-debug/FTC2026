package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * 正方形の4つの角を順にまわって原点へ戻る
 *   driveTo(X, Y, 向き) … スタート地点を原点とした座標(X, Y)へ行き、向きをその角度にする
 *   spinTo(向き)        … その場で、スタート時を0°とした絶対角度へ向く
 */
@Autonomous(name = "cloudplay", group = "Auto")
public class AutoSquareTurning extends LinearOpMode {

    @Override
    public void runOpMode() {
        Drivetrain drive = new Drivetrain(hardwareMap, this, telemetry);

        telemetry.addData("状態", "準備OK。ロボットを動かさず待ってください");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        ElapsedTime total = new ElapsedTime();

        drive.driveTo(0, 30, 0);

        double used = total.seconds();

        drive.stop();

        while (opModeIsActive()) {
            telemetry.addData("所要時間 (s)", "%.2f", used);
            telemetry.addData("センサー向き (deg)", "%.1f  (0付近なら元に戻っている)", drive.getHeading());
            telemetry.addData("センサーX (in)", "%.2f", drive.getX());
            telemetry.addData("センサーY (in)", "%.2f", drive.getY());
            telemetry.update();
            sleep(20);
        }
    }
}