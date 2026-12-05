package org.firstinspires.ftc.teamcode.TeleOps;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

/*
 Normal teleop. gamepad1 drives, gamepad2 runs the mechanisms.

 gamepad1: sticks = drive/turn
           cross  = aim lock on/off (turns the robot to face the april tag)
           circle = aim lock off
 gamepad2: dpad up/down    = shooter on / reverse
           dpad left/right = shooter speed -/+ (trim when auto speed is on)
           circle          = auto shooter speed on/off (based on distance to tag)
           triangle/square = intake out / in
           bumpers         = shooter angle

 Outtake needs an encoder plugged in or the shooter PID wont work.
*/
@TeleOp(name = "TelePID", group = "TeleOp")
public class TelePID extends LinearOpMode {

    private DcMotor FLW, BLW, FRW, BRW;
    private DcMotorEx Outtake, Outtake2;     // DcMotorEx so we can read velocity
    private Servo Shooter_Angle;
    private Limelight3A limelight;
    //  private CRServo Stopper;

    // ---- shooter (speeds are in ticks per second) ----
    double targetVel = 1500;     // manual speed, dpad left/right changes it
    double velStep = 50;         // how much one dpad press changes the speed
    double maxTps = 2800;        // free speed of the motor, used for kF and limits
    double atSpeedRange = 50;    // within this many ticks/s = ready to shoot

    // shooter PID gains. tune kF first, then kP, then a little kD
    double kF = 1.0 / maxTps;    // feedforward, does most of the work
    double kP = 0.0005;
    double kI = 0;               // leave at 0 unless it never reaches the target
    double kD = 0.00002;
    double iMax = 0.3;           // caps the integral so it cant wind up

    // PID memory, dont change these
    double shootIntegral = 0, shootLastError = 0;
    boolean shootFirst = true;
    ElapsedTime shootTimer = new ElapsedTime();

    // ---- limelight aim ----
    int pipeline = 0;            // the april tag pipeline number on the limelight
    int tagId = -1;              // -1 = any tag, or put a specific tag id
    double maxAge = 100;         // ms, ignore results older than this
    double aimP = 0.02;          // turn power per degree off center
    double aimD = 0.001;
    double aimS = 0.05;          // small minimum power so it doesnt stall near center
    double aimDeadband = 1.0;    // degrees, closer than this counts as aligned
    double aimMaxTurn = 0.6;
    double turnSign = 1;         // change to -1 if it turns away from the tag

    // aim PID memory
    double aimLastError = 0;
    boolean aimFirst = true;
    ElapsedTime aimTimer = new ElapsedTime();

    // ---- distance to shooter speed ----
    // measure these on the robot (inches and degrees), distance is off these
    double camHeight = 10.0;     // camera lens to floor
    double tagHeight = 29.5;     // middle of the tag to floor
    double camAngle = 20.0;      // how far the camera is tilted up

    // distance (inches, smallest to biggest) and the shooter speed that works there
    // these are placeholders, shoot from each distance and fix them
    double[] distTable = {36, 60, 84, 108, 132};
    double[] velTable = {1100, 1300, 1500, 1750, 2000};
    double filterAlpha = 0.2;    // smooths the auto speed so it doesnt jump around

    // ---- state ----
    boolean aimLock = false;
    boolean autoVel = true;
    boolean shooterWasOn = false;
    double velTrim = 0;                    // dpad adjustment on top of the auto speed
    double lastDistance = Double.NaN;      // last good distance, NaN until we see a tag
    double smoothTarget = Double.NaN;
    ElapsedTime distanceAge = new ElapsedTime();

    // last button states so a press only counts once
    boolean lastCross = false, lastCircle2 = false;
    boolean lastLeft = false, lastRight = false;

    @Override
    public void runOpMode() throws InterruptedException {
        FLW = hardwareMap.dcMotor.get("FLW");
        BLW = hardwareMap.dcMotor.get("BLW");
        FRW = hardwareMap.dcMotor.get("FRW");
        BRW = hardwareMap.dcMotor.get("BRW");
        Outtake = hardwareMap.get(DcMotorEx.class, "Outtake");
        Outtake2 = hardwareMap.get(DcMotorEx.class, "Outtake2");
//        IntakeandCarrier = hardwareMap.dcMotor.get("IntakeandCarrier");
        Shooter_Angle = hardwareMap.servo.get("Shooter_Angle");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(pipeline);
        limelight.setPollRateHz(100);
        limelight.start();           // results are never valid if this isnt called

        for (DcMotor m : new DcMotor[]{FLW, BLW, FRW, BRW, Outtake, Outtake2,}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // flywheels coast down instead of braking
        Outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

//        FRW.setDirection(DcMotorSimple.Direction.REVERSE);
//        BRW.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // ---- Drive ----
            double y = gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x * -0.8;

            // ---- Limelight ----
            // angles is null if we dont see a good tag
            double[] angles = getTagAngles(limelight.getLatestResult());
            boolean seesTag = angles != null;
            double tx = seesTag ? angles[0] : Double.NaN;
            double ty = seesTag ? angles[1] : Double.NaN;

            // update the distance whenever we see the tag, even with aim lock off
            if (seesTag) {
                double d = getDistance(ty);
                if (!Double.isNaN(d)) {
                    lastDistance = d;
                    distanceAge.reset();
                }
            }

            // ---- Aim lock ----
            if (gamepad1.cross && !lastCross) {
                aimLock = !aimLock;
                resetAim();
            }
            lastCross = gamepad1.cross;

            if (gamepad1.circle && aimLock) {
                aimLock = false;
                resetAim();
            }

            // while locked the PID takes over turning, left stick still drives
            boolean aligned = false;
            if (aimLock) {
                if (seesTag) {
                    rx = turnSign * aimPID(tx);
                    aligned = Math.abs(tx) < aimDeadband;
                } else {
                    resetAim();   // lost the tag, driver turns manually until it comes back
                }
            }

            // mecanum math, rx may have been replaced by the aim lock above
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

            double fl = (y + x + rx) / denominator;
            double bl = (y - x + rx) / denominator;
            double fr = (y - x - rx) / denominator;
            double br = (y + x - rx) / denominator;

            FLW.setPower(-fl);
            BLW.setPower(-bl);
            FRW.setPower(fr);
            BRW.setPower(br);

            // ---- Shooter speed ----
            if (gamepad2.circle && !lastCircle2) {
                autoVel = !autoVel;
                smoothTarget = Double.NaN;
            }
            lastCircle2 = gamepad2.circle;

            // auto only works after weve seen the tag at least once
            boolean useAuto = autoVel && !Double.isNaN(lastDistance);

            // dpad left/right changes the trim in auto and the target speed in manual
            double step = 0;
            if (gamepad2.dpad_right && !lastRight) step += velStep;
            if (gamepad2.dpad_left && !lastLeft) step -= velStep;
            if (useAuto) {
                velTrim += step;
            } else {
                targetVel += step;
                targetVel = Math.max(0, Math.min(maxTps, targetVel));
            }
            lastRight = gamepad2.dpad_right;
            lastLeft = gamepad2.dpad_left;

            // goalVel is the speed the PID is trying to hit
            double goalVel;
            if (useAuto) {
                double raw = tableVelocity(lastDistance) + velTrim;
                raw = Math.max(0, Math.min(maxTps, raw));
                if (Double.isNaN(smoothTarget)) {
                    smoothTarget = raw;
                } else {
                    smoothTarget += filterAlpha * (raw - smoothTarget);
                }
                goalVel = smoothTarget;
            } else {
                goalVel = targetVel;
            }

            // ---- Shooter ----
            double vel = Outtake.getVelocity();   // ticks per second
            double shootPower;
            boolean shooterOn = false;

            if (gamepad2.dpad_up) {
                shooterOn = true;
                if (!shooterWasOn) resetShooter();   // start the PID fresh each spin up
                shootPower = shooterPID(goalVel, vel);
            } else if (gamepad2.dpad_down) {
                shootPower = -0.5;   // reverse, no PID
            } else {
                shootPower = 0;
            }
            shooterWasOn = shooterOn;

            Outtake.setPower(shootPower);
            Outtake2.setPower(-shootPower);

            // ---- Intake ----
            double intakePower;
            if (gamepad2.triangle) {
                intakePower = -1;
            } else if (gamepad2.square) {
                intakePower = 1;
            } else {
                intakePower = 0;
            }
//            IntakeandCarrier.setPower(intakePower);

            // ---- Angle ----
            // servo stays where it was last set
            if (gamepad2.right_bumper) {
                Shooter_Angle.setPosition(0.5);
            } else if (gamepad2.left_bumper) {
                Shooter_Angle.setPosition(0);
            }

            // ---- Flower ramp ----
//            if (gamepad2.right_trigger > 0.1) {
//                FlowerR.setPosition(1);
//                FlowerL.setPosition(0);
//            } else if (gamepad2.left_trigger > 0.1) {
//                FlowerR.setPosition(0);
//                FlowerL.setPosition(1);
//            }
//
//            // ---- Stopper (continuous servo) ----
//            double stopperPower;
//            if (gamepad2.square) {
//                stopperPower = 1;
//            } else if (gamepad2.cross) {
//                stopperPower = -1;
//            } else {
//                stopperPower = 0;
//            }
//            Stopper.setPower(stopperPower);

            // ---- Telemetry ----
            telemetry.addData("Aim", aimLock ? (seesTag ? (aligned ? "LOCKED" : "tracking") : "searching") : "off");
            telemetry.addData("tx", seesTag ? String.format("%.2f", tx) : "none");
            telemetry.addData("Speed mode", useAuto ? "auto" : "manual");
            telemetry.addData("Distance", Double.isNaN(lastDistance) ? "unknown"
                    : String.format("%.1f in (%.1fs ago)", lastDistance, distanceAge.seconds()));
            telemetry.addData("Trim", velTrim);
            telemetry.addData("Shooter target", "%.0f", goalVel);
            telemetry.addData("Shooter actual", "%.0f", vel);
            telemetry.addData("Shooter power", "%.3f", shootPower);
            telemetry.addData("At speed", shooterOn && Math.abs(goalVel - vel) < atSpeedRange);
            telemetry.addData("Intake", intakePower);
            telemetry.addData("Angle servo", Shooter_Angle.getPosition());
            telemetry.update();
        }

        // stop everything when the opmode ends
        limelight.stop();
        FLW.setPower(0);
        BLW.setPower(0);
        FRW.setPower(0);
        BRW.setPower(0);
        Outtake.setPower(0);
        Outtake2.setPower(0);
//        IntakeandCarrier.setPower(0);
//        Stopper.setPower(0);
    }

    // returns {tx, ty} in degrees, or null if there isnt a good tag
    // tx is + when the tag is to the right, ty is + when its above center
    private double[] getTagAngles(LLResult result) {
        if (result == null || !result.isValid() || result.getStaleness() > maxAge) {
            return null;
        }
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) return null;

        if (tagId < 0) {
            return new double[]{result.getTx(), result.getTy()};
        }
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getFiducialId() == tagId) {
                return new double[]{tag.getTargetXDegrees(), tag.getTargetYDegrees()};
            }
        }
        return null;
    }

    // distance in inches from the camera (not the shooter) using ty
    // distance = (tagHeight - camHeight) / tan(camAngle + ty)
    private double getDistance(double ty) {
        double ang = Math.toRadians(camAngle + ty);
        double t = Math.tan(ang);
        if (ang <= 0 || ang >= Math.PI / 2 || Math.abs(t) < 0.001) return Double.NaN;
        double d = (tagHeight - camHeight) / t;
        return d > 0 ? d : Double.NaN;
    }

    // finds the shooter speed for a distance by blending between the two nearest
    // table rows. past either end of the table it just uses the first/last value
    private double tableVelocity(double dist) {
        int n = Math.min(distTable.length, velTable.length);
        if (n == 0) return targetVel;
        if (dist <= distTable[0]) return velTable[0];
        if (dist >= distTable[n - 1]) return velTable[n - 1];
        for (int i = 0; i < n - 1; i++) {
            if (dist <= distTable[i + 1]) {
                double part = (dist - distTable[i]) / (distTable[i + 1] - distTable[i]);
                return velTable[i] + part * (velTable[i + 1] - velTable[i]);
            }
        }
        return velTable[n - 1];
    }

    private void resetShooter() {
        shootIntegral = 0;
        shootLastError = 0;
        shootFirst = true;
        shootTimer.reset();
    }

    // returns motor power 0 to 1
    // power = kF*target + kP*error + kI*integral + kD*derivative
    private double shooterPID(double target, double measured) {
        double dt = shootTimer.seconds();
        shootTimer.reset();
        if (dt <= 0 || dt > 0.5) dt = 0.02;   // in case the first loop gives a bad time

        double error = target - measured;

        // integral is capped so it cant build up forever
        if (kI != 0) {
            shootIntegral += error * dt;
            shootIntegral = Math.max(-iMax / kI, Math.min(iMax / kI, shootIntegral));
        } else {
            shootIntegral = 0;
        }

        double deriv = shootFirst ? 0 : (error - shootLastError) / dt;
        shootFirst = false;
        shootLastError = error;

        double out = kF * target + kP * error + kI * shootIntegral + kD * deriv;
        return Math.max(0, Math.min(1, out));
    }

    private void resetAim() {
        aimLastError = 0;
        aimFirst = true;
        aimTimer.reset();
    }

    // takes tx (degrees off center) and returns a turn power that pushes it to 0
    // positive = turn right, towards a tag on the right
    private double aimPID(double error) {
        double dt = aimTimer.seconds();
        aimTimer.reset();
        if (dt <= 0 || dt > 0.5) dt = 0.02;

        double deriv = aimFirst ? 0 : (error - aimLastError) / dt;
        aimFirst = false;
        aimLastError = error;

        if (Math.abs(error) < aimDeadband) return 0;   // close enough, stop turning

        double out = aimP * error + aimD * deriv + Math.signum(error) * aimS;
        return Math.max(-aimMaxTurn, Math.min(aimMaxTurn, out));
    }
}

