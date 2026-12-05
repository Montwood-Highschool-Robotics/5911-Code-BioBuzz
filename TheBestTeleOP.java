package org.firstinspires.ftc.teamcode.TeleOps;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@TeleOp
public class TheBestTeleOP extends LinearOpMode {
    private DcMotor FLW;
    private DcMotor FRW;
    private DcMotor BLW;
    private DcMotor BRW;
    private DcMotor Outtake2;
    private DcMotor Outtake;
    private CRServo Carrier;
    private DcMotor Intake;
    private Servo Shooter_Angle;
    private Servo Flower_Ramp;
    private Servo Flower_Ramp2;
    public void runOpMode() throws InterruptedException {
        DcMotor FRW = hardwareMap.dcMotor.get("FRW");
        DcMotor FLW = hardwareMap.dcMotor.get("FLW");
        DcMotor BRW = hardwareMap.dcMotor.get("BRW");
        DcMotor BLW = hardwareMap.dcMotor.get("BLW");
        DcMotor Intake = hardwareMap.dcMotor.get("Intake");
        DcMotor Outtake = hardwareMap.dcMotor.get("Outtake");
        DcMotor Outtake2 = hardwareMap.dcMotor.get("Outtake2");
        CRServo Carrier = hardwareMap.crservo.get("Carrier");
        Servo Shooter_Angle = hardwareMap.servo.get("Shooter_Angle");
        Servo Flower_Ramp = hardwareMap.servo.get("Flower_Ramp");
        // Servo Flower_Ramp2 = hardwareMap.servo.get("Flower_Ramp2");
        telemetry.addData("Status","Initialized");
        telemetry.update();



        /*

              Gamepad1
          - joysticks to move
          - dpad for flower ramp, dpad down = flower ramp down



        */






        waitForStart();
        while (opModeIsActive()) {
            FLW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            BLW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            FRW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            BRW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


            BRW.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            FRW.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            BLW.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            FLW.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = -.8 * (-gamepad1.right_stick_x);

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), .65);
            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;
            // BASE DRIVING

            FLW.setPower(-frontLeftPower);
            BLW.setPower(-backLeftPower);
            FRW.setPower(frontRightPower);
            BRW.setPower(backRightPower);

//            telemetry.addData("Outtake2 Motor Power",Outtake2.getPower());
//            telemetry.addData("Outtake Motor Power",Outtake.getPower());
//            telemetry.addData("Servo",Shooter_Angle.getPosition());
//            telemetry.addData("FLW",FLW.getPower());
//            telemetry.addData("BLW",BLW.getPower());
//            telemetry.addData("FRW",FRW.getPower());
//            telemetry.addData("BRW",BRW.getPower());
//            telemetry.update();


            if (gamepad1.dpad_down) {
                Flower_Ramp.setPosition(90);
            }
            if (gamepad1.dpad_up) {
                Flower_Ramp.setPosition(180);
            }


            if (gamepad2.left_trigger_pressed ) {
                Intake.setPower(-.57);
            }
            else if (gamepad2.right_trigger_pressed) {
                Intake.setPower(.57);
            }
            else {
                Intake.setPower(0);
            }
            if (gamepad2.left_bumper) {
                Carrier.setPower(-1);
            }
            else if (gamepad2.right_bumper) {
                Carrier.setPower(1);
            }
            else {
                Carrier.setPower(0);
            }
            if (gamepad2.square) {
                Outtake.setPower(.55);
                Outtake2.setPower(-.55);
                // BASE POWER
            }
            if (gamepad2.dpad_left) {
                Outtake.setPower(.58);
                Outtake2.setPower(-.58);
                // LOW POWER .3 extra
            }
            if (gamepad2.dpad_down) {
                Outtake.setPower(.6);
                Outtake2.setPower(-.6);
                // LOW POWER .5 extra
            }
            if (gamepad2.dpad_right) {
                Outtake.setPower(.62);
                Outtake2.setPower(-62);
                // LOW POWER .7 extra
            }
            if (gamepad2.dpad_up) {
                Outtake.setPower(.65);
                Outtake2.setPower(-.65);
                // LOW POWER .10 extra
            }
            if (gamepad2.triangle) {
                Outtake.setPower(0);
                Outtake2.setPower(0);
            }






























            /*
                if (gamepad1.triangle) {
                    FLW.setPower(1);
                }
                if (gamepad1.circle) {
                    FRW.setPower(1);
                }                         DO NOT DELETE, USED FOR TESTING CONGIGURATION
                if (gamepad1.cross) {
                    BLW.setPower(1);
                }
                if (gamepad1.square) {
                    BRW.setPower(1);
                }

             */


        }

    }
}

