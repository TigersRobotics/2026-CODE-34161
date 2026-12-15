package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class MotorServoTesting extends OpMode {
    int servoId = 0;
    int motorId = 0;

    int maxServoId = 8;
    int maxMotorId = 8;


    Servo servo;
    DcMotor motor;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "S" + servoId);
        motor = hardwareMap.get(DcMotor.class, "" + motorId);
    }

    @Override
    public void loop() {
        boolean changed = false;
        if(gamepad1.dpadRightWasPressed()) {
            servoId = (servoId + 1) % maxServoId;
            changed = true;
        }

        if(gamepad1.circleWasPressed()) {
            motorId = (motorId + 1) % maxMotorId;
            changed = true;
        }

        if(changed) {
            servo = hardwareMap.get(Servo.class, "S" + servoId);
            motor = hardwareMap.get(DcMotor.class, "" + motorId);
        }


        servo.setPosition(gamepad1.left_stick_y);
        motor.setPower(gamepad1.right_stick_y);
        telemetry.addData("Current Servo ID: ", servoId);
        telemetry.addData("Current Motor ID: ", motorId);

    }
}
