package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;


@TeleOp(name = "Field Centric Drive (Advanced)")
public class feildrobotcentric extends LinearOpMode {

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private CRServo ll, lr;
    private IMU imu;

    // Field-centric toggle tracking
    private boolean isFieldCentric = true;
    private boolean lastTogglePress = false;

    @Override
    public void runOpMode() {
        // ---- Motor Mapping ----
        frontLeft  = hardwareMap.get(DcMotor.class, "dfl");
        frontRight = hardwareMap.get(DcMotor.class, "dfr");
        backLeft   = hardwareMap.get(DcMotor.class, "dbl");
        backRight  = hardwareMap.get(DcMotor.class, "dbr");

        // Servo mapping
        ll = hardwareMap.get(CRServo.class, "ll");
        lr = hardwareMap.get(CRServo.class, "lr");

        // Typical mecanum motor directions
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Motors brake when no power
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---- Correct IMU orientation (confirmed by you) ----
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,  // ✔ Confirmed
                        RevHubOrientationOnRobot.UsbFacingDirection.DOWN    // ✔ Confirmed
                )
        );
        imu.initialize(parameters);
        sleep(500);

        telemetry.addLine("IMU Initialized\nPress Y to zero heading.");
        telemetry.addLine("Press A to toggle Field/Robot centric.");
        telemetry.update();

        // Heading reference & reset debounce
        double headingOffset = 0;
        boolean lastYPress = false;  // for heading reset

        waitForStart();

        while (opModeIsActive()) {

            // --- Get IMU data ---
            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            double rawHeading = orientation.getYaw(AngleUnit.RADIANS);

            // Debounced heading reset using Y
            if (gamepad1.y && !lastYPress) {
                headingOffset = rawHeading;
            }
            lastYPress = gamepad1.y;

            // Adjust heading
            double heading = rawHeading - headingOffset;

            // --- Field/Robot-Centric Toggle (press A) ---
            if (gamepad1.a && !lastTogglePress) {
                isFieldCentric = !isFieldCentric;
            }
            lastTogglePress = gamepad1.a;

            // --- Read joystick input ---
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            // --- Speed modes ---
            double speedMultiplier = 1.0;
            if (gamepad1.right_bumper) speedMultiplier = 0.4;
            if (gamepad1.left_bumper) speedMultiplier = 1.0;

            //servo move
            if (gamepad1.a) {
                ll.setPower(0.5);
                lr.setPower(-0.5);

            }
            else {
                ll.setPower(0);
                lr.setPower(0);
            }


            x  *= speedMultiplier;
            y  *= speedMultiplier;
            rx *= speedMultiplier;

            // --- Apply field-centric transform only if enabled ---
            double rotatedX = x;
            double rotatedY = y;

            if (isFieldCentric) {
                rotatedX = x * Math.cos(heading) - y * Math.sin(heading);
                rotatedY = x * Math.sin(heading) + y * Math.cos(heading);
            }


            // --- Motor power calculation ---
            double denominator = Math.max(Math.abs(rotatedY) + Math.abs(rotatedX) + Math.abs(rx), 1);
            double fl = (rotatedY + rotatedX + rx) / denominator;
            double bl = (rotatedY - rotatedX + rx) / denominator;
            double fr = (rotatedY - rotatedX - rx) / denominator;
            double br = (rotatedY + rotatedX - rx) / denominator;

            frontLeft.setPower(fl);
            backLeft.setPower(bl);
            frontRight.setPower(fr);
            backRight.setPower(br);

            // --- Debug Telemetry ---
            telemetry.addLine("📊 **Drive Debug Info**");
            telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(heading));
            telemetry.addData("Raw Yaw (deg)", "%.2f", Math.toDegrees(rawHeading));
            telemetry.addData("Drive Mode", isFieldCentric ? "🌎 Field-Centric" : "🤖 Robot-Centric");
            telemetry.addData("Speed", speedMultiplier == 1.0 ? "⚡ Fast" : "🐢 Slow");
            telemetry.addData("Correction Active", Math.abs(rx) < 0.02 ? "Yes" : "Manual");
            telemetry.addLine("Press 'Y' to re-zero heading");
            telemetry.addLine("Press 'A' to toggle drive mode");
            telemetry.update();
        }
    }
}
