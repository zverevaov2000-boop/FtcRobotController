package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="PushkaTestOp",group="TeleOp")
public class PushkaTestOp extends LinearOpMode {
    private DcMotor motorPushka = null;
    private CRServo servoPushka = null;

    private boolean motorIsOn = false;
    boolean xWasPressed = false;

    @Override
    public void runOpMode() {

        motorPushka = hardwareMap.get(DcMotor.class, "motorPushka");
        servoPushka = hardwareMap.get(CRServo.class, "servoPushka");

        motorPushka.setPower(0);
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.y) {
                servoPushka.setPower(1);
            } else if (gamepad1.a) {
                servoPushka.setPower(-1);
            } else {
                servoPushka.setPower(0);
            }


            if (gamepad1.x && !xWasPressed) {
                motorIsOn = !motorIsOn;
            }
            xWasPressed = gamepad1.x;
            if (motorIsOn) {
                motorPushka.setPower(1.0);
            } else {
                motorPushka.setPower(0.0);
            }
        }
    }
}
