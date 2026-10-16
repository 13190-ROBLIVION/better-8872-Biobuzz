package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;


@TeleOp(name="teleop_v0", group="Linear Opmode")
public class teleop_v0 extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor leftFrontMotor;
    private DcMotor leftBackMotor;
    private DcMotor rightFrontMotor;
    private DcMotor rightBackMotor;

    private static final double DEADZONE = 0.05;

    @Override
    public void runOpMode() {
        leftFrontMotor = hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBackMotor = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontMotor = hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBackMotor = hardwareMap.get(DcMotor.class, "right_back_drive");

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            double max;

            double axial = -gamepad1.left_stick_y;
            double lat   = gamepad1.left_stick_x;
            double yaw   = gamepad1.right_stick_x;

            if (Math.abs(axial) < DEADZONE) {
                axial = 0;
            }

            if (Math.abs(lat) < DEADZONE) {
                lat = 0;
            }

            if (Math.abs(yaw) < DEADZONE) {
                yaw = 0;
            }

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

            /*
            leftFrontPower  = gamepad1.x ? 1.0 : 0.0; 
            leftBackPower   = gamepad1.a ? 1.0 : 0.0;
            rightFrontPower = gamepad1.y ? 1.0 : 0.0; 
            rightBackPower  = gamepad1.b ? 1.0 : 0.0;
            */

            rightBackMotor.setPower(leftFrontPower);
            rightFrontMotor.setPower(rightFrontPower);
            leftBackMotor.setPower(leftBackPower);
            rightBackMotor.setPower(rightBackPower);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left", "%4.2f", leftFrontPower);
            telemetry.addData("Front right", "%4.2f", rightFrontPower);
            telemetry.addData("Back left", "%4.2f", leftBackPower);
            telemetry.addData("Back right", "%4.2f", rightBackPower);
            telemetry.update();
        }
    }
}
