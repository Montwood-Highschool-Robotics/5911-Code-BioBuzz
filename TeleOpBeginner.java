// Before entering this code I wanted to warn you of the Doom and despair it will cause you
// up until this point this code has been edited for a total of 1 hour , be sure to update this when used
// such as to warn future editors.
package org.firstinspires.ftc.teamcode.TeleOps;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class TeleOpBeginner extends LinearOpMode {
    private DcMotor FLW;
    private DcMotor FRW;
    private DcMotor BLW;
    private DcMotor BRW;
    private DcMotor Outtake;
    private DcMotor Intake;
    private CRServo Carrier;

    public void runOpMode() throws InterruptedException {
        DcMotor FRW = hardwareMap.dcMotor.get("FRW");
        DcMotor FLW = hardwareMap.dcMotor.get("FLW");
        DcMotor BRW = hardwareMap.dcMotor.get("BRW");
        DcMotor BLW = hardwareMap.dcMotor.get("BLW");
        DcMotor Outtake = hardwareMap.dcMotor.get("Outtake");
        DcMotor Intake = hardwareMap.dcMotor.get("Intake");
        CRServo Carrier = hardwareMap.crservo.get("Carrier");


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

            // Outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);  posibly being used
            // Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER); possibly being used



            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = -.8 * (gamepad1.right_stick_x);

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), .65);
            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;

            FLW.setPower(frontLeftPower * 0.5);
            BLW.setPower(backLeftPower * 0.5);
            FRW.setPower(frontRightPower * 0.5);
            BRW.setPower(backRightPower * 0.5);

            if(gamepad2.right_trigger >.05){
                Outtake.setPower(gamepad2.right_trigger);
            }
            while (gamepad2.left_bumper) {
                Carrier.setPower(1);
            }
            if (gamepad2.left_trigger >.05) {
                Intake.setPower(gamepad2.right_trigger);
            }

        }

    }
}

