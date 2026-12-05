package org.firstinspires.ftc.teamcode.ram;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
@Autonomous
public class phsHELP extends LinearOpMode {

    private DcMotor leftwheel;
    private DcMotor rightwheel;

    @Override
    public void runOpMode()throws InterruptedException{

        leftwheel = hardwareMap.dcMotor.get("leftwheel");
        rightwheel = hardwareMap.dcMotor.get("rightwheel");

        waitForStart();
        while (opModeIsActive()){
            leftwheel.setPower(1);
            rightwheel.setPower(1);
        }
    }
}
