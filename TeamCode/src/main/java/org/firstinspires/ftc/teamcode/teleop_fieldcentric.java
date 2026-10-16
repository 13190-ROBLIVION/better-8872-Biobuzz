package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


@TeleOp(name="teleop_fieldcentric", group="Linear Opmode")
public class teleop_fieldcentric extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor leftFrontMotor;
    private DcMotor leftBackMotor;
    private DcMotor rightFrontMotor;
    private DcMotor rightBackMotor;

    RevHubOrientationOnRobot orientation =
            new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
            );
    private IMU imu;

    private static final double DEADZONE = 0.05;

    @Override
    public void runOpMode() {
        leftFrontMotor = hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBackMotor = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontMotor = hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBackMotor = hardwareMap.get(DcMotor.class, "right_back_drive");

        imu = hardwareMap.get(IMU.class, "imu");
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        imu.initialize(new IMU.Parameters(orientation));

        waitForStart();
        runtime.reset();
        imu.resetYaw();

        while (opModeIsActive()) {
            double max;

            double axial = -gamepad1.left_stick_y;
            double lat   = gamepad1.left_stick_x;
            double yaw   = gamepad1.right_stick_x;

            double botHeading =
                    imu.getRobotYawPitchRollAngles()
                            .getYaw(AngleUnit.RADIANS);

            if (Math.abs(axial) < DEADZONE) {
                axial = 0;
            }

            if (Math.abs(lat) < DEADZONE) {
                lat = 0;
            }

            if (Math.abs(yaw) < DEADZONE) {
                yaw = 0;
            }

            // rotated vectors
            axial = lat * Math.sin(-botHeading) + axial * Math.cos(-botHeading);
            lat   = lat * Math.cos(-botHeading) - axial * Math.sin(-botHeading);

            double leftFrontPower  = axial + lat + yaw;
            double rightFrontPower = axial - lat - yaw;
            double leftBackPower   = axial - lat + yaw;
            double rightBackPower  = axial + lat - yaw;

            max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));

            if (max > 1.0) {
                leftFrontPower /= max;
                rightFrontPower /= max;
                leftBackPower /= max;
                rightBackPower /= max;
            }

            rightBackMotor.setPower(leftFrontPower);
            rightFrontMotor.setPower(rightFrontPower);
            leftBackMotor.setPower(leftBackPower);
            rightBackMotor.setPower(rightBackPower);

            double headingDegrees =
                    imu.getRobotYawPitchRollAngles()
                            .getYaw(AngleUnit.DEGREES);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left", "%4.2f", leftFrontPower);
            telemetry.addData("Front right", "%4.2f", rightFrontPower);
            telemetry.addData("Back left", "%4.2f", leftBackPower);
            telemetry.addData("Back right", "%4.2f", rightBackPower);

            telemetry.addData("Heading", "%.2f", headingDegrees);
            telemetry.update();
        }
    }
}
