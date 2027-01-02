package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/** FLOWERからPOLLENを回収するモーター（Config名: collect_motor） */
public class Collector {
    public static final double DEFAULT_POWER = 1.0;

    // 回収と逆に回ったら REVERSE に変える
    private static final DcMotorSimple.Direction COLLECT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    private final DcMotor motor;
    private double power = DEFAULT_POWER;

    public Collector(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, "collect_motor");
        motor.setDirection(COLLECT_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
    }

    /** 回収・吐き出しの強さ（0〜1）。次の start() / reverse() から反映 */
    public void setPower(double p) { power = Range.clip(p, 0.0, 1.0); }
    public double getPower() { return power; }

    /** 回収（stop() を呼ぶまで止まらない） */
    public void start() { motor.setPower(power); }

    /** 逆回転（詰まったPOLLENを戻す用） */
    public void reverse() { motor.setPower(-power); }

    public void stop() { motor.setPower(0); }
}
