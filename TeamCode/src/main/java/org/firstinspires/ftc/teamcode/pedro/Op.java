package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Ope", group = "Pedro")
public class Op extends OpMode {

    private RobotHardware robot;
    private RobotHardware.shoot_seq shootState = RobotHardware.shoot_seq.Idle;
    private boolean previousA = false;
    private long seqStepStartMs = 0L;
    private long feedRampStartMs = 0L;

    private static final long STOPPER_TO_FEED_DELAY_MS = 80L;
    private static final long FEED_HOLD_MS = 350L;
    private static final long INTAKE_PULSE_MS = 1000L;
    private static final double SEQ_RPM_RAMP_TOTAL = 100.0; // +100 RPM from first to last ball

    private double startingHeading;

    private boolean holdMode = false;
    private boolean turretManualOverride = false;
    private boolean shooterOn = false;
    private boolean intakeOn = false;
    private boolean flowerDown = false;

    private boolean previousb = false;
    private boolean previousX = false;
    private boolean previousRightBumper = false;
    private boolean previousLeftBumper = false;

    private boolean previousDpadUp = false;
    private boolean previousDpadRight = false;
    private boolean previousDpadLeft = false;

    private boolean vibrating = false;
    private long lastRumbleTime = 0;

    private double targetRpm = 3000.0;

    @Override
    public void init() {
        robot = new RobotHardware(hardwareMap);
        robot.setStartingPose(56, 8, 90);

        telemetry.addLine("Pedro Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.clearBulkCaches();
        robot.updatePose();

        startingHeading = robot.getHeading();
        robot.centerTurret();
        robot.setFlower(false);
    }

    @Override
    public void loop() {
        robot.clearBulkCaches();
        robot.updatePose();

        double voltage = robot.getBatteryVoltage();
        double voltageScale = robot.getVoltageCompensationScale();

        // DRIVER INPUT
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        double turretStickY = -gamepad1.right_stick_y;

        // HOLD MODE TOGGLE
        if (gamepad1.dpad_up && !previousDpadUp) {
            holdMode = !holdMode;
            if (holdMode) {
                robot.holdPose();
            }
        }
        previousDpadUp = gamepad1.dpad_up;

        // TURRET AUTO-AIM OVERRIDE TOGGLE (x)
        if (gamepad1.x && !previousX) {
            turretManualOverride = !turretManualOverride;
            robot.resetTurretManualState();
        }
        previousX = gamepad1.x;

        // TARGET RPM ADJUSTMENT
        if (gamepad1.dpad_right && !previousDpadRight) {
            targetRpm += 50.0;
        }
        if (gamepad1.dpad_left && !previousDpadLeft) {
            targetRpm -= 50.0;
        }
        previousDpadRight = gamepad1.dpad_right;
        previousDpadLeft = gamepad1.dpad_left;
        targetRpm = Math.max(0.0, Math.min(RobotHardware.FULL_POWER_RPM, targetRpm));

        // SHOOTER TOGGLE
        boolean rightBumper = gamepad1.right_bumper;
        if (rightBumper && !previousRightBumper) {
            shooterOn = !shooterOn;
            if (!shooterOn) {
                shootState = RobotHardware.shoot_seq.Idle;
                robot.stopShooterHard();
                gamepad1.stopRumble();
                vibrating = false;
            }
        }
        previousRightBumper = rightBumper;

        // FLOWER TOGGLE
        boolean b = gamepad1.b;
        if (b && !previousb) {
            flowerDown = !flowerDown;
            robot.setFlower(flowerDown);
        }
        previousb = b;

        // INTAKE TOGGLE
        boolean leftBumper = gamepad1.left_bumper;
        if (leftBumper && !previousLeftBumper) {
            intakeOn = !intakeOn;
        }
        previousLeftBumper = leftBumper;

        // DRIVETRAIN (dpad_down = slow mode)
        double speed = gamepad1.dpad_down ? 0.35 : 1.0;
        if (!holdMode) {
            robot.driveFieldRelative(forward, strafe, turn, speed);
        }

        // SHOOTING SEQUENCE TRIGGER (A)
        boolean aPressed = gamepad1.a;
        boolean aRising = aPressed && !previousA;
        previousA = aPressed;

        boolean shooterActiveForSeq = shooterOn;
        boolean stopperOpenForSeq = gamepad1.y;
        double feederPowerForSeq = gamepad1.right_trigger;
        boolean intakeActiveForSeq = intakeOn;

        long now = System.currentTimeMillis();
        double seqTargetRpm = targetRpm;

        if (aRising && shootState == RobotHardware.shoot_seq.Idle) {
            shooterOn = true;
            shooterActiveForSeq = true;
            seqStepStartMs = now;
            shootState = RobotHardware.shoot_seq.Spinup;
        }

        if (!shooterOn && shootState != RobotHardware.shoot_seq.Idle) {
            shootState = RobotHardware.shoot_seq.Shutdown;
        }

        switch (shootState) {
            case Idle:
                // Manual driver controls stay active
                break;

            case Spinup:
                shooterActiveForSeq = true;
                stopperOpenForSeq = false;
                feederPowerForSeq = 0.0;
                if (Math.abs(robot.getCalibratedShooterRpm() - targetRpm) <= RobotHardware.RPM_WINDOW) {
                    stopperOpenForSeq = true;
                    seqStepStartMs = now;
                    shootState = RobotHardware.shoot_seq.OpenStopper;
                }
                break;

            case OpenStopper:
                shooterActiveForSeq = true;
                stopperOpenForSeq = true;
                feederPowerForSeq = 0.0;
                if (now - seqStepStartMs >= STOPPER_TO_FEED_DELAY_MS) {
                    seqStepStartMs = now;
                    feedRampStartMs = now; // Start the +100 RPM ramp here
                    shootState = RobotHardware.shoot_seq.FeedTrigger;
                }
                break;

            case FeedTrigger:
                shooterActiveForSeq = true;
                stopperOpenForSeq = true;
                feederPowerForSeq = 1.0; // Equivalent to holding right_trigger
            {
                double progress = Math.min(1.0, (double) (now - feedRampStartMs) / (FEED_HOLD_MS + INTAKE_PULSE_MS));
                seqTargetRpm = targetRpm + (SEQ_RPM_RAMP_TOTAL * progress);
            }
            if (now - seqStepStartMs >= FEED_HOLD_MS) {
                intakeOn = true;
                intakeActiveForSeq = true;
                seqStepStartMs = now;
                shootState = RobotHardware.shoot_seq.IntakePulse;
            }
            break;

            case IntakePulse:
                shooterActiveForSeq = true;
                stopperOpenForSeq = true;
                feederPowerForSeq = 1.0;
                intakeActiveForSeq = true;
            {
                double progress = Math.min(1.0, (double) (now - feedRampStartMs) / (FEED_HOLD_MS + INTAKE_PULSE_MS));
                seqTargetRpm = targetRpm + (SEQ_RPM_RAMP_TOTAL * progress);
            }
            if (now - seqStepStartMs >= INTAKE_PULSE_MS) {
                shootState = RobotHardware.shoot_seq.Shutdown;
            }
            break;

            case Shutdown:
                shooterOn = false;
                intakeOn = false;
                shooterActiveForSeq = false;
                stopperOpenForSeq = false;
                feederPowerForSeq = 0.0;
                intakeActiveForSeq = false;
                robot.stopShooterHard();
                gamepad1.stopRumble();
                vibrating = false;
                shootState = RobotHardware.shoot_seq.Idle;
                break;
        }

        // Clamp ramped target RPM to safe ceiling
        seqTargetRpm = Math.min(RobotHardware.FULL_POWER_RPM, seqTargetRpm);

        // Apply intake state (manual toggle or sequence pulse)
        robot.setIntakeEnabled(intakeActiveForSeq, voltageScale);

        // Single shooter + turret + stopper + feeder update
        RobotHardware.ShooterStatus status = robot.updateShooter(
                shooterActiveForSeq,
                seqTargetRpm,
                voltageScale,
                stopperOpenForSeq,
                feederPowerForSeq,
                turretManualOverride,
                turretStickY
        );

        // RPM READY & RUMBLE
        if (status.withinRpm) {
            if (!vibrating || now - lastRumbleTime >= 750) {
                gamepad1.rumble(1.0, 1.0, 1000);
                vibrating = true;
                lastRumbleTime = now;
            }
        } else if (vibrating) {
            gamepad1.stopRumble();
            vibrating = false;
        }

        // TELEMETRY
        telemetry.addLine("=== SHOOTER ===");
        telemetry.addData("Shoot State", shootState.name());
        telemetry.addData("Battery (V)", "%.2f (x%.2f)", voltage, voltageScale);
        telemetry.addData("Shooter", shooterActiveForSeq ? "ON" : "OFF");
        telemetry.addData("Base Target RPM", "%.0f", targetRpm);
        telemetry.addData("Active Target RPM", "%.0f", seqTargetRpm);
        telemetry.addData("Actual RPM (cal)", "%.0f", status.calibratedRpm);
        telemetry.addData("Raw RPM (uncal)", "%.0f", status.rawRpm);
        telemetry.addData("RPM Error", "%.0f", seqTargetRpm - status.calibratedRpm);
        telemetry.addData("RPM Ready", status.withinRpm ? "YES" : "NO");
        telemetry.addData("Target Ticks/Sec", "%.1f", status.commandedVelocity);
        telemetry.addData("Measured Ticks/Sec", "%.1f", status.measuredVelocity);
        telemetry.addData("Motor Power", "%.2f", robot.getShooterPower());

        telemetry.addLine("=== DRIVE ===");
        telemetry.addData("Start Heading (deg)", Math.toDegrees(startingHeading));
        telemetry.addData("Robot Heading", Math.toDegrees(robot.getHeading()));
        telemetry.addData("Turret Mode", turretManualOverride ? "MANUAL (OVERRIDE)" : "AUTO");
        telemetry.addData("Turret Position", status.turretPosition);
        telemetry.addData("Global X", robot.getRobotX());
        telemetry.addData("Global Y", robot.getRobotY());
        telemetry.addData("Hold Mode", holdMode ? "ACTIVE" : "INACTIVE");

        telemetry.addLine("=== MECHANISMS ===");
        telemetry.addData("Intake", intakeActiveForSeq ? "ON" : "OFF");
        telemetry.addData("Intake Vel", "%.0f", robot.getIntakeVelocity());
        telemetry.addData("Feeder Vel", "%.0f", robot.getFeederVelocity());
        telemetry.addData("Motor Current (A)", robot.getShooterCurrentAmps());
        telemetry.addData("Motor Connection", robot.getShooterConnectionInfo());
        telemetry.addData("Motor Port", robot.getShooterPortNumber());
        telemetry.addData("Motor Type", robot.getShooterMotorTypeName());
        telemetry.addData("Raw Position", robot.getShooterPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        gamepad1.stopRumble();
        if (robot != null) {
            robot.stopAll();
        }
    }
}