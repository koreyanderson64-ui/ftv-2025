package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@TeleOp(name = "Field Centric Drive (Correct Orientation)")
public class MecanumDrive extends LinearOpMode {

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private IMU imu;

    @Override
    public void runOpMode() {

        // ---- Motor Mapping ----
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

        // Typical mecanum motor directions
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        // ---- INIT IMU with correct HUB orientation ----
        // Control Hub:
        // - Logo faces RIGHT
        // - USB port faces DOWN
        imu = hardwareMap.get(IMU.class, "imu");

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.DOWN
                )
        );

        imu.initialize(parameters);

        telemetry.addLine("IMU Initialized\nReady!");
        telemetry.update();

        // Zero-heading reference
        double headingOffset = 0;

        waitForStart();

        while (opModeIsActive()) {

            // Get IMU heading
            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            double heading = orientation.getYaw(AngleUnit.RADIANS) - headingOffset;

            // Reset heading with Y button
            if (gamepad1.y) {
                headingOffset = orientation.getYaw(AngleUnit.RADIANS);
            }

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

            if (gamepad1.right_bumper) speedMultiplier = 0.4;  // Slow mode
            if (gamepad1.left_bumper)  speedMultiplier = 1.0;  // Fast mode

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
