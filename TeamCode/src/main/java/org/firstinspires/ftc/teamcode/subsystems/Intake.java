package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    private final DcMotor intake, intake2;

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "Intake");
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake2 = hardwareMap.get(DcMotor.class, "Intake2");
        intake2.setDirection(DcMotor.Direction.FORWARD);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPower(double power) {
        intake.setPower(power);
        intake2.setPower(power);
    }

    public void on()      { setPower(1.0); }
    public void off()     { setPower(0.0); }
    public void reverse() { setPower(-1.0); }
}
