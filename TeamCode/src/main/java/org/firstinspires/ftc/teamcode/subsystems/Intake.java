package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake {
    public double intakePower;
    private DcMotor intake = null;

    public void init (HardwareMap hwMap, Telemetry telemetry) {
        intake = hwMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void runIntake () {
        intake.setPower(intakePower);
    }
    public void setPower(double power) {
        intakePower = power;
        intake.setPower(power);
    }

    public void on() {
        setPower(1);
    }
    public void reverse() {
        setPower(-1);
    }
    public void off() {
        setPower(0);
    }
}