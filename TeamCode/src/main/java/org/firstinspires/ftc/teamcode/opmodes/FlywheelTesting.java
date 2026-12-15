package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp
public class FlywheelTesting extends OpMode {
    DcMotor flywheelA;
    DcMotor flywheelB;


    @Override
    public void init() {
        flywheelA = hardwareMap.get(DcMotor.class, "0");
        flywheelB = hardwareMap.get(DcMotor.class, "1");

        flywheelA.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelB.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop() {
        flywheelB.setPower(gamepad1.right_stick_y);
        flywheelA.setPower(gamepad1.right_stick_y);
    }
}
