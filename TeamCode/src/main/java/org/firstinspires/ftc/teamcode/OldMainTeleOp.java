package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/*
 * Competition teleop.
 *
 * The flywheel/launcher spins up automatically when you press PLAY and
 * stays on until you press STOP on the Driver Hub.
 *   Right bumper -> feeds balls (windmill) once the flywheel is up to speed.
 *   Left trigger -> reverses the intake AND the windmill.
 *   Press B      -> optional: toggle the flywheel off/on mid-match.
 */
@Disabled
@TeleOp(name = "CompetitionTeleOpTest", group = "MainTeleOps") public class OldMainTeleOp extends OpMode {
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;

    // ---------- Launcher ----------
    public static int LAUNCHER_TARGET_VELOCITY = 1250;
    public static int LAUNCHER_MIN_VELOCITY = 1200;

    // ---------- State ----------
    boolean flywheelOn = true;     // flywheel runs from Play until Stop (B toggles it)
    boolean lastB = false;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    double intakePower;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
    }

    /**
     * Runs once when the driver presses PLAY: spin up the flywheel.
     */
    @Override
    public void start() {
        flywheelOn = true;
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
    }

    @Override
    public void loop() {
        // ----- Driving -----
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        // ----- B button toggles the flywheel on/off (edge-detected, optional) -----
        if (gamepad1.b && !lastB) {
            flywheelOn = !flywheelOn;
        }
        lastB = gamepad1.b;

        // ----- Intake + launcher -----
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        launch();
        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        // ----- Telemetry -----
        telemetry.addData("Flywheel on", flywheelOn);
        telemetry.addData("Flywheel velocity", "%.0f", launcher.getVelocity());
    }

    /**
     * Runs once when the driver presses STOP.
     */
    @Override
    public void stop() {
        launcher.setVelocity(0);
        windmillServo.setPower(0);
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    /**
     * Flywheel stays spinning (started in start()). The windmill reverses
     * whenever the intake is reversing. Otherwise the right bumper runs it
     * forward once the flywheel is up to speed.
     */
    void launch() {
        launcher.setVelocity(flywheelOn ? LAUNCHER_TARGET_VELOCITY : 0);

        if (intakePower < -0.05) {
            // Intake is reversing (left trigger), so reverse the windmill too
            windmillServo.setPower(-1);
        } else if (flywheelOn && gamepad1.right_bumper && launcher.getVelocity() > LAUNCHER_MIN_VELOCITY) {
            windmillServo.setPower(1);
            intakePower += 0.5;
        } else {
            windmillServo.setPower(0);
        }
    }

}