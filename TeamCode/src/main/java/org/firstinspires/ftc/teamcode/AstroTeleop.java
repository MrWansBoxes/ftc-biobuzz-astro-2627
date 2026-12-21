package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Astro Box TeleOp, BIOBUZZ 2026-27.
 * Based on the goBILDA mecanum StarterBot TeleOp, rewritten for our robot.
 *
 * Hardware config names (Driver Station):
 *   Control Hub   servo port 0  gate  (Continuous Rotation Servo)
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
 *   Hold right bumper   shooter on
 *   Tap B               feeder on, tap B again to turn it off
 *   Hold left bumper    feeder backward while held (clear a jam)
 *   Tap A               open the gate, tap A again to close it
 *   D-pad up / down     open move longer / shorter (tuning, see GATE_OPEN_TIME)
 *   D-pad right / left  close move longer / shorter (tuning, see GATE_CLOSE_TIME)
 */

@TeleOp(name = "Astro TeleOp", group = "Astro")
public class AstroTeleop extends OpMode {

    // ---------- Tuning values. Change these first. ----------

    // Shooter power, 0 to 1. Raise it if shots fall short, lower it if they go long.
    static final double SHOOTER_POWER = 1.0;

    static final double FEEDER_POWER = 1.0;
    static final double FEEDER_UNJAM_POWER = -0.6;

    // The gate servo is in continuous rotation mode, so it can't go to a set position.
    // Each tap of A spins it one way for GATE_OPEN_TIME or GATE_CLOSE_TIME seconds, then stops.
    // Put the gate in the CLOSED spot by hand before every match.
    static final double GATE_POWER = 0.4;       // spin speed, 0 to 1
    static final double GATE_OPEN_TIME = 0.2;   // seconds the open move runs
    static final double GATE_CLOSE_TIME = 0.3;  // seconds the close move runs
    static final double GATE_TIME_STEP = 0.02;  // how much one D-pad tap changes a move time
    // The first tap should open the gate. If it closes instead, flip this to FORWARD.
    static final DcMotorSimple.Direction GATE_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // If a mechanism spins the wrong way on the first test, flip it here.
    static final DcMotorSimple.Direction SHOOTER_DIRECTION = DcMotorSimple.Direction.REVERSE;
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
    private CRServo gate;

    // Gate starts closed. Tapping A flips it.
    private boolean gateOpen = false;
    private boolean aWasPressed = false;
    private final ElapsedTime gateTimer = new ElapsedTime();
    private double gateMoveTime = 0;              // how long the current move runs
    private double gateOpenTime = GATE_OPEN_TIME;   // D-pad up/down changes this live
    private double gateCloseTime = GATE_CLOSE_TIME; // D-pad right/left changes this live
    private boolean upWasPressed = false;
    private boolean downWasPressed = false;
    private boolean rightWasPressed = false;
    private boolean leftWasPressed = false;

    // Feeder starts off. Tapping B flips it.
    private boolean feederOn = false;
    private boolean bWasPressed = false;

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
        gate    = hardwareMap.get(CRServo.class, "gate");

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

        // FLOAT so the flywheel coasts down instead of slamming to a stop.
        shooter.setDirection(SHOOTER_DIRECTION);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Plain power control. Our shooter encoder counts backward, so we don't use it.
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gate.setDirection(GATE_DIRECTION);
        gate.setPower(0);   // gate does not move on INIT

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        intake.setPower(intakePower);

        shootAndFeed();
        updateGate();

        telemetry.addData("Shooter", "%.2f", gamepad1.right_bumper ? SHOOTER_POWER : 0.0);
        telemetry.addData("Gate", "%s  (open %.2f s, close %.2f s)", gateOpen ? "OPEN" : "CLOSED",
                gateOpenTime, gateCloseTime);
        telemetry.addData("Feeder", "%s (%.2f)", feederOn ? "ON" : "OFF", feederPower);
        telemetry.addData("Intake", "%.2f", intakePower);
        telemetry.addData("Drive", "LF %.2f  RF %.2f  LB %.2f  RB %.2f",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setPower(0);
        feeder.setPower(0);
        intake.setPower(0);
        gate.setPower(0);
    }

    void shootAndFeed() {
        shooter.setPower(gamepad1.right_bumper ? SHOOTER_POWER : 0);

        // Only act on the moment B goes down, so holding B doesn't flip the feeder every loop.
        if (gamepad1.b && !bWasPressed) {
            feederOn = !feederOn;
        }
        bWasPressed = gamepad1.b;

        if (gamepad1.left_bumper) {
            feederPower = FEEDER_UNJAM_POWER;   // unjam overrides while held
        } else {
            feederPower = feederOn ? FEEDER_POWER : 0;
        }
        feeder.setPower(feederPower);
    }

    void updateGate() {
        // D-pad tuning. Takes effect on the next tap of A.
        if (gamepad1.dpad_up && !upWasPressed) gateOpenTime += GATE_TIME_STEP;
        if (gamepad1.dpad_down && !downWasPressed) gateOpenTime = Math.max(0.02, gateOpenTime - GATE_TIME_STEP);
        if (gamepad1.dpad_right && !rightWasPressed) gateCloseTime += GATE_TIME_STEP;
        if (gamepad1.dpad_left && !leftWasPressed) gateCloseTime = Math.max(0.02, gateCloseTime - GATE_TIME_STEP);
        upWasPressed = gamepad1.dpad_up;
        downWasPressed = gamepad1.dpad_down;
        rightWasPressed = gamepad1.dpad_right;
        leftWasPressed = gamepad1.dpad_left;

        boolean moving = gateTimer.seconds() < gateMoveTime;

        // Only act on the moment A goes down, so holding A doesn't flip the gate every loop.
        if (gamepad1.a && !aWasPressed) {
            // If it's still mid-move, reverse for only as long as it already moved,
            // so it goes back to where it started instead of overshooting.
            gateOpen = !gateOpen;
            gateMoveTime = moving ? gateTimer.seconds() : (gateOpen ? gateOpenTime : gateCloseTime);
            gateTimer.reset();
            moving = true;
        }
        aWasPressed = gamepad1.a;

        gate.setPower(moving ? (gateOpen ? GATE_POWER : -GATE_POWER) : 0);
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
