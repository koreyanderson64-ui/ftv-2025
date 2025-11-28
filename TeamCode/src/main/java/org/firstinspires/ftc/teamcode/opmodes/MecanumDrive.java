package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@TeleOp(name = "Field Centric Drive (Improved)")
public class MecanumDrive extends LinearOpMode {

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private IMU imu;

    @Override
    public void runOpMode() {

        // ---- Motor Mapping ----
        frontLeft  = hardwareMap.get(DcMotor.class, "dfl");
        frontRight = hardwareMap.get(DcMotor.class, "dfr");
        backLeft   = hardwareMap.get(DcMotor.class, "dbl");
        backRight  = hardwareMap.get(DcMotor.class, "dbr");

        // Typical mecanum motor directions
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        // Motors brake when no power
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---- Correct IMU orientation ----
        // Your comment said LOGO FACES RIGHT, so:
        imu = hardwareMap.get(IMU.class, "imu");

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.DOWN
                )
        );

        imu.initialize(parameters);
        sleep(500);  // Helps stabilize IMU data

        telemetry.addLine("IMU Initialized\nReady!");
        telemetry.update();

        // Heading reference
        double headingOffset = 0;
        boolean lastYPress = false;

        waitForStart();

        while (opModeIsActive()) {

            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            double rawHeading = orientation.getYaw(AngleUnit.RADIANS);

            // Debounced heading reset
            if (gamepad1.y && !lastYPress) {
                headingOffset = rawHeading;
            }
            lastYPress = gamepad1.y;

            double heading = rawHeading - headingOffset;

            // -------------------
            // Read gamepad input
            // -------------------
            double y = -gamepad1.left_stick_y;   // forward/back
            double x = gamepad1.left_stick_x;    // strafe
            double rx = gamepad1.right_stick_x;  // rotation

            // -------------------
            // Speed modes
            // -------------------
            double speedMultiplier = 1.0;
            if (gamepad1.right_bumper) speedMultiplier = 0.4;
            if (gamepad1.left_bumper)  speedMultiplier = 1.0;

            x  *= speedMultiplier;
            y  *= speedMultiplier;
            rx *= speedMultiplier;

            // -------------------
            // Field-centric math
            // -------------------
            double rotatedX = x * Math.cos(heading) - y * Math.sin(heading);
            double rotatedY = x * Math.sin(heading) + y * Math.cos(heading);


            // -------------------
            // Motor powers
            // -------------------
            double denominator = Math.max(Math.abs(rotatedY) + Math.abs(rotatedX) + Math.abs(rx), 1);
            double fl = (rotatedY + rotatedX + rx) / denominator;
            double bl = (rotatedY - rotatedX + rx) / denominator;
            double fr = (rotatedY - rotatedX - rx) / denominator;
            double br = (rotatedY + rotatedX - rx) / denominator;

            // Apply power
            frontLeft.setPower(fl);
            backLeft.setPower(bl);
            frontRight.setPower(fr);
            backRight.setPower(br);

            // -------------------
            // TELEMETRY
            // -------------------
            telemetry.addData("Heading (deg)", Math.toDegrees(heading));
            telemetry.addData("Mode", speedMultiplier == 1.0 ? "Fast" : "Slow");
            telemetry.update();
        }
    }
}

