package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/*

BIOBUZZ Path Planner で生成（2026-12-15 19:05）
アライアンス: 赤
スタート姿勢（フィールド座標・基準点）: x=-14.5in, y=-61.5in, 向き=90°（C1）
基準点のずれ（外形の中心から）: 前 0in, 左 0in
ポッドプロファイル: キャリブレーション（2026-12-15）
座標は driveTo / spinTo と同じオドメトリ座標（スタート時の基準点が原点、前+X、左+Y、左回り+）*/
/*

正方形の4つの角を順にまわって原点へ戻る
driveTo(X, Y, 向き) … スタート地点を原点とした座標(X, Y)へ行き、向きをその角度にする
spinTo(向き)        … その場で、スタート時を0°とした絶対角度へ向く*/
@Autonomous(name = "GeneratedAuto", group = "Auto")
public class GeneratedAuto extends LinearOpMode {

    @Override
    public void runOpMode() {
        Drivetrain drive = new Drivetrain(hardwareMap, this, telemetry);

        telemetry.addData("状態", "準備OK。ロボットを動かさず待ってください");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        ElapsedTime total = new ElapsedTime();

        drive.driveTo(38, 40, 90);     // 座標(38, 40)へ 向き90°
        drive.driveTo(107.5, 19, 180); // 座標(107.5, 19)へ 向き180°
        drive.spinBy(180);             // 向き0°へ（左回り180°）
        drive.driveTo(117, 9.5, 0);    // 座標(117, 9.5)へ 向き0°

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