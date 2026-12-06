package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/*
 * Astro Box TeleOp, BIOBUZZ 2026-27.
 * Based on the goBILDA mecanum StarterBot TeleOp, rewritten for our robot.
 *
 * Hardware config names (Driver Station):
 *   Control Hub   port 1  intake
 *   Control Hub   port 2  right_front_drive
 *   Control Hub   port 3  right_back_drive
 *   Expansion Hub port 0  left_front_drive
 *   Expansion Hub port 1  feeder      (surgical tubing wheels that push balls into the shooter)
 *   Expansion Hub port 2  left_back_drive
 *   Expansion Hub port 3  shooter     (flywheel, goBILDA 6000 RPM, encoder plugged in next to it)
 *
 * Controls (gamepad 1):
 *   Left stick          drive + strafe
 *   Right stick X       turn
 *   Right trigger       intake in
 *   Left trigger        intake out
 *   Hold right bumper   spin up shooter, feeder runs by itself once shooter is at speed
 *   Hold left bumper    feeder backward (clear a jam)
 *
 * Servos are not in this file yet.
 */

@TeleOp(name = "Astro TeleOp", group = "Astro")
public class AstroTeleop extends OpMode {

    // ---------- Tuning values. Change these first. ----------

    // Shooter speed in encoder ticks per second. The 6000 RPM motor has 28 ticks per revolution,
    // so RPM = ticks/sec / 28 * 60. 1250 is about 2680 RPM.
    static final double SHOOTER_TARGET_VELOCITY = 1250;
    // Feeder only runs once the shooter is above this speed.
    static final double SHOOTER_MIN_VELOCITY = 1200;

    static final double FEEDER_POWER = 1.0;
    static final double FEEDER_UNJAM_POWER = -0.6;

    // If a mechanism spins the wrong way on the first test, flip it here.
    static final DcMotorSimple.Direction SHOOTER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction FEEDER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ---------- Hardware ----------

    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;
    private DcMotor intake;
    private DcMotor feeder;
    private DcMotorEx shooter;

    // Kept as fields so telemetry can show them.
    private double leftFrontPower, rightFrontPower, leftBackPower, rightBackPower;
    private double intakePower, feederPower;

    @Override
    public void init() {
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake  = hardwareMap.get(DcMotor.class, "intake");
        feeder  = hardwareMap.get(DcMotor.class, "feeder");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        // Pushing the left stick forward must drive the robot forward.
        // If a wheel spins backward on the first test, flip that wheel's line.
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setDirection(INTAKE_DIRECTION);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        feeder.setDirection(FEEDER_DIRECTION);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Shooter holds a set speed using its encoder. FLOAT so the flywheel coasts down
        // instead of slamming to a stop.
        shooter.setDirection(SHOOTER_DIRECTION);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // goBILDA's values for a 6000 RPM flywheel.
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        intake.setPower(intakePower);

        shootAndFeed();

        double shooterVelocity = shooter.getVelocity();
        telemetry.addData("Shooter", "%.0f / %.0f ticks/s  %s", shooterVelocity,
                gamepad1.right_bumper ? SHOOTER_TARGET_VELOCITY : 0.0,
                shooterVelocity > SHOOTER_MIN_VELOCITY ? "READY" : "");
        telemetry.addData("Feeder", "%.2f", feederPower);
        telemetry.addData("Intake", "%.2f", intakePower);
        telemetry.addData("Drive", "LF %.2f  RF %.2f  LB %.2f  RB %.2f",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setVelocity(0);
        feeder.setPower(0);
        intake.setPower(0);
    }

    void shootAndFeed() {
        if (gamepad1.right_bumper) {
            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
            // Only feed once the flywheel is fast enough for a good shot.
            feederPower = shooter.getVelocity() > SHOOTER_MIN_VELOCITY ? FEEDER_POWER : 0;
        } else {
            shooter.setVelocity(0);
            feederPower = gamepad1.left_bumper ? FEEDER_UNJAM_POWER : 0;
        }
        feeder.setPower(feederPower);
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower  = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower   = forward - strafe + rotate;
        rightBackPower  = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));
        if (max > 1.0) {
            leftFrontPower  /= max;
            rightFrontPower /= max;
            leftBackPower   /= max;
            rightBackPower  /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }
}
