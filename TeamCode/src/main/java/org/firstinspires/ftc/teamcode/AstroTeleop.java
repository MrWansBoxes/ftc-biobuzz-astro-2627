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
 *   Hold right bumper   shooter on, held at SHOOTER_TARGET_RPM
 *   Tap B               feeder on, tap B again to turn it off
 *   Hold left bumper    feeder backward while held (clear a jam)
 *   Tap A               open the gate, tap A again to close it
 *   D-pad up / down     open move longer / shorter (tuning, see GATE_OPEN_TIME)
 *   D-pad right / left  close move longer / shorter (tuning, see GATE_CLOSE_TIME)
 */

@TeleOp(name = "Astro TeleOp", group = "Astro")
public class AstroTeleop extends OpMode {

    // ---------- Tuning values. Change these first. ----------

    // Shooter speed to hold, in RPM. Raise it if shots fall short, lower it if they go long.
    static final double SHOOTER_TARGET_RPM = 1500;
    // "READY" shows on the Driver Station when the speed is within this many RPM of the target.
    static final double SHOOTER_READY_RANGE = 75;
    // How the shooter holds its speed. We do this here instead of with setVelocity() because our
    // encoder counts backward compared to the motor, which makes setVelocity() run at full power.
    static final double SHOOTER_F = 1.0 / 6000;  // base power per RPM of target (6000 = motor max RPM)
    static final double SHOOTER_P = 0.0006;      // extra power per RPM too slow. Lower it if the speed surges.
    static final double SHOOTER_I = 0.0006;      // slow correction for friction and a draining battery
    // Encoder ticks per turn of the shooter motor. 28 is for the bare 6000 RPM goBILDA motor.
    static final double SHOOTER_TICKS_PER_REV = 28.0;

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

    // Shooter speed control.
    private final ElapsedTime shooterLoopTimer = new ElapsedTime(); // time since the last loop
    private final ElapsedTime shooterOnTimer = new ElapsedTime();   // time since the shooter turned on
    private boolean shooterWasOn = false;
    private boolean shooterEncoderProblem = false;
    private double shooterCorrection = 0;
    private double shooterPower = 0;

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
        // Our own speed control in updateShooter() sets the power, so the hub's is off.
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gate.setDirection(GATE_DIRECTION);
        gate.setPower(0);   // gate does not move on INIT

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    // Runs after INIT and before play, so the RPM shows then too.
    @Override
    public void init_loop() {
        telemetry.addData("Shooter RPM", "%.0f", shooterRpm());
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        intake.setPower(intakePower);

        double rpm = shooterRpm();
        updateShooter(rpm);
        updateFeeder();
        updateGate();

        boolean ready = gamepad1.right_bumper && Math.abs(SHOOTER_TARGET_RPM - rpm) < SHOOTER_READY_RANGE;
        telemetry.addData("Shooter RPM", "%.0f / %.0f  %s", rpm, SHOOTER_TARGET_RPM, ready ? "READY" : "");
        telemetry.addData("Shooter power", "%.2f", shooterPower);
        if (shooterEncoderProblem) {
            telemetry.addData("WARNING", "no shooter RPM reading, check the encoder cable");
        }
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

    // Shooter speed in RPM. Always positive, because our encoder counts backward.
    double shooterRpm() {
        return Math.abs(shooter.getVelocity()) / SHOOTER_TICKS_PER_REV * 60.0;
    }

    // Holds the shooter at SHOOTER_TARGET_RPM while right bumper is held.
    void updateShooter(double rpm) {
        double dt = shooterLoopTimer.seconds();
        shooterLoopTimer.reset();

        if (!gamepad1.right_bumper) {
            shooterWasOn = false;
            shooterPower = 0;
            shooter.setPower(0);
            return;
        }
        if (!shooterWasOn) {
            shooterWasOn = true;
            shooterEncoderProblem = false;
            shooterCorrection = 0;
            shooterOnTimer.reset();
        }

        // On for a second with no speed reading: the encoder cable is out or the wheel is stuck.
        // Fall back to the base power so it can't run away to full speed.
        if (shooterOnTimer.seconds() > 1.0 && rpm < 100) {
            shooterEncoderProblem = true;
        }

        double basePower = SHOOTER_F * SHOOTER_TARGET_RPM;
        if (shooterEncoderProblem) {
            shooterPower = basePower;
        } else {
            double error = SHOOTER_TARGET_RPM - rpm;
            // Only build up the slow correction near the target, so it doesn't overshoot on spin-up.
            if (Math.abs(error) < 300) {
                shooterCorrection += SHOOTER_I * error * dt;
                shooterCorrection = Math.max(-0.2, Math.min(0.2, shooterCorrection));
            }
            shooterPower = basePower + SHOOTER_P * error + shooterCorrection;
        }
        shooterPower = Math.max(0, Math.min(1, shooterPower));
        shooter.setPower(shooterPower);
    }

    void updateFeeder() {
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
