package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class RobotHardware {

    // HardwareMap device names (must match Robot Controller config)
    public static final String DEVICE_TURRET = "turret";
    public static final String DEVICE_STOPPER = "stopper";
    public static final String DEVICE_FLOWER = "flower";
    public static final String DEVICE_SHOOTER = "shm";
    public static final String DEVICE_INTAKE = "im";
    public static final String DEVICE_FEEDER = "fm";

    // Turret & aiming constants
    public static final double SERVO_CENTER = 0.5;
    public static final double SERVO_RANGE = Math.toRadians(360.0);
    public static final double TURRET_ZERO_OFFSET = 0.0;
    public static final double TURRET_MANUAL_DEADBAND = 0.12;
    public static final double TURRET_MANUAL_SPEED_PER_SEC = 0.45;
    public static final double TURRET_SMOOTHING_ALPHA = 0.25; // 0..1, lower = smoother
    public static final double TURRET_MIN_WRITE_DELTA = 0.004;

    public static final double TARGET_X = 57.0;
    public static final double TARGET_Y_LOW_X = 57.0;
    public static final double TARGET_Y_HIGH_X = 85.0;

    // Shooter & transfer constants
    public static final double RPM_WINDOW = 100.0;
    public static final double TICKS_PER_REV = 28.0;
    public static final double SHOOTER_GEAR_RATIO = 1.0;
    public static final double RPM_CALIBRATION_SCALE = 4500.0 / 3500.0;
    public static final double FULL_POWER_RPM = 4500.0;

    public static final double SHOOTER_PIDF_P = 1.305;
    public static final double SHOOTER_PIDF_I = 0.0;
    public static final double SHOOTER_PIDF_D = 0.0;
    public static final double SHOOTER_PIDF_F = 18.724;

    public static final double NOMINAL_VOLTAGE = 12.6;
    public static final double MIN_COMP_VOLTAGE = 9.5;
    public static final double MAX_VOLTAGE_SCALE = 1.35;

    public static final double INTAKE_MAX_TICKS_PER_SEC = 2200.0;
    public static final double FEEDER_MAX_TICKS_PER_SEC = 2200.0;

    public static final double STOPPER_OPEN_POS = 0.75;
    public static final double STOPPER_CLOSED_POS = 0.55;
    public static final double FLOWER_DOWN_POS = 0.12;
    public static final double FLOWER_UP_POS = 0.525;

    public enum shoot_seq {
        Idle,
        Spinup,
        OpenStopper,
        FeedTrigger,
        IntakePulse,
        Shutdown
    }

    public static class ShooterStatus {
        public final double commandedVelocity;
        public final double turretPosition;
        public final double measuredVelocity;
        public final double rawRpm;
        public final double calibratedRpm;
        public final boolean withinRpm;

        public ShooterStatus(
                double commandedVelocity,
                double turretPosition,
                double measuredVelocity,
                double rawRpm,
                double calibratedRpm,
                boolean withinRpm
        ) {
            this.commandedVelocity = commandedVelocity;
            this.turretPosition = turretPosition;
            this.measuredVelocity = measuredVelocity;
            this.rawRpm = rawRpm;
            this.calibratedRpm = calibratedRpm;
            this.withinRpm = withinRpm;
        }
    }

    private final Follower follower;
    private final List<LynxModule> hubs;
    private final VoltageSensor batteryVoltageSensor;

    private final Servo turret;
    private final Servo stopper;
    private final Servo flower;

    private final DcMotorEx shooter;
    private final DcMotorEx intake;
    private final DcMotorEx feeder;

    private DcMotor.RunMode appliedShooterMode = null;
    private double currentTurretPosition = SERVO_CENTER;
    private double lastWrittenTurretPosition = SERVO_CENTER;
    private double smoothedStickInput = 0.0;
    private long lastTurretUpdateNs = 0L;

    public RobotHardware(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next()
                : null;

        turret = requireHardware(hardwareMap, Servo.class, DEVICE_TURRET);
        stopper = requireHardware(hardwareMap, Servo.class, DEVICE_STOPPER);
        flower = requireHardware(hardwareMap, Servo.class, DEVICE_FLOWER);

        shooter = requireHardware(hardwareMap, DcMotorEx.class, DEVICE_SHOOTER);
        intake = requireHardware(hardwareMap, DcMotorEx.class, DEVICE_INTAKE);
        feeder = requireHardware(hardwareMap, DcMotorEx.class, DEVICE_FEEDER);

        // Shooter init (tuned PIDF + reversed direction)
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setVelocityPIDFCoefficients(
                SHOOTER_PIDF_P, SHOOTER_PIDF_I, SHOOTER_PIDF_D, SHOOTER_PIDF_F
        );
        setShooterMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Transfer / intake init
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feeder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        stopAll();
    }

    private static <T extends HardwareDevice> T requireHardware(
            HardwareMap hardwareMap, Class<T> deviceClass, String deviceName
    ) {
        try {
            return hardwareMap.get(deviceClass, deviceName);
        } catch (IllegalArgumentException ex) {
            throw new IllegalArgumentException(
                    "Missing HardwareMap device '" + deviceName + "' (" + deviceClass.getSimpleName() + ")",
                    ex
            );
        }
    }

    // Shared power & cache helpers
    public void clearBulkCaches() {
        if (hubs == null) return;
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    public double getBatteryVoltage() {
        if (batteryVoltageSensor == null) return NOMINAL_VOLTAGE;
        double v = batteryVoltageSensor.getVoltage();
        return v > 1.0 ? v : NOMINAL_VOLTAGE;
    }

    public double getVoltageCompensationScale() {
        double safeVoltage = Math.max(MIN_COMP_VOLTAGE, getBatteryVoltage());
        double scale = NOMINAL_VOLTAGE / safeVoltage;
        return Math.max(0.5, Math.min(MAX_VOLTAGE_SCALE, scale));
    }

    public void stopAll() {
        stopShooterHard();
        setIntakeVelocity(0.0, 1.0);
        setFeederVelocity(0.0, 1.0);
        stopDrivetrain();
    }

    // =========================================================
    // 1. DRIVETRAIN
    // =========================================================
    public void setStartingPose(double x, double y, double headingDeg) {
        follower.setPose(new Pose(x, y, Math.toRadians(headingDeg)));
    }

    public void updatePose() {
        follower.update();
    }

    public double getRobotX() {
        return follower.pose().x();
    }

    public double getRobotY() {
        return follower.pose().y();
    }

    public double getHeading() {
        return follower.pose().heading();
    }

    public void holdPose() {
        follower.hold(follower.pose());
    }

    public void driveFieldRelative(double forward, double strafe, double turn, double speedScale) {
        double heading = getHeading();
        double robotForward = forward * Math.cos(heading) + strafe * Math.sin(heading);
        double robotStrafe = -forward * Math.sin(heading) + strafe * Math.cos(heading);
        follower.manual(robotForward * speedScale, robotStrafe * speedScale, turn * speedScale);
    }

    public void stopDrivetrain() {
        follower.stop();
    }

    // =========================================================
    // 2. TRANSFER / INTAKE
    // =========================================================
    public void setIntakeEnabled(boolean enabled, double voltageScale) {
        double targetVel = enabled ? (INTAKE_MAX_TICKS_PER_SEC * voltageScale) : 0.0;
        intake.setVelocity(targetVel);
    }

    public void setIntakeVelocity(double ticksPerSec, double voltageScale) {
        intake.setVelocity(ticksPerSec * voltageScale);
    }

    public double getIntakeVelocity() {
        return intake.getVelocity();
    }

    public void setFeederFromTrigger(double triggerValue, double voltageScale) {
        double targetVel = triggerValue * FEEDER_MAX_TICKS_PER_SEC * voltageScale;
        feeder.setVelocity(targetVel);
    }

    public void setFeederVelocity(double ticksPerSec, double voltageScale) {
        feeder.setVelocity(ticksPerSec * voltageScale);
    }

    public double getFeederVelocity() {
        return feeder.getVelocity();
    }

    public void setStopperOpen(boolean open) {
        stopper.setPosition(open ? STOPPER_OPEN_POS : STOPPER_CLOSED_POS);
    }

    public void setFlower(boolean down) {
        flower.setPosition(down ? FLOWER_DOWN_POS : FLOWER_UP_POS);
    }

    // =========================================================
    // 3. SHOOTER (FLYWHEEL + TURRET)
    // =========================================================
    public ShooterStatus updateShooter(
            boolean shooterEnabled,
            double targetRpm,
            double voltageScale,
            boolean stopperOpen,
            double feederPowerFraction
    ) {
        return updateShooter(
                shooterEnabled,
                targetRpm,
                voltageScale,
                stopperOpen,
                feederPowerFraction,
                false,
                0.0
        );
    }

    public ShooterStatus updateShooter(
            boolean shooterEnabled,
            double targetRpm,
            double voltageScale,
            boolean stopperOpen,
            double feederPowerFraction,
            boolean manualTurretAim,
            double turretStickInput
    ) {
        setStopperOpen(stopperOpen);
        setFeederFromTrigger(feederPowerFraction, voltageScale);

        double commandedVelocity = setShooterTargetRpm(shooterEnabled, targetRpm, voltageScale);
        double turretPosition = manualTurretAim
                ? aimTurretManual(turretStickInput)
                : aimTurretAtTarget();

        double measuredVelocity = getShooterVelocity();
        double rawRpm = getRawShooterRpm();
        double calibratedRpm = getCalibratedShooterRpm();
        boolean withinRpm = shooterEnabled && Math.abs(calibratedRpm - targetRpm) <= RPM_WINDOW;

        return new ShooterStatus(
                commandedVelocity,
                turretPosition,
                measuredVelocity,
                rawRpm,
                calibratedRpm,
                withinRpm
        );
    }

    public void resetTurretManualState() {
        smoothedStickInput = 0.0;
        lastTurretUpdateNs = System.nanoTime();
    }

    public void centerTurret() {
        turret.setPosition(0.5);
        currentTurretPosition = SERVO_CENTER;
        lastWrittenTurretPosition = SERVO_CENTER;
        resetTurretManualState();
        turret.setPosition(currentTurretPosition);
    }

    public double aimTurretManual(double stickInput) {
        long nowNs = System.nanoTime();
        double dtSec = (lastTurretUpdateNs == 0L)
                ? 0.02
                : Math.min(0.05, (nowNs - lastTurretUpdateNs) / 1_000_000_000.0);
        lastTurretUpdateNs = nowNs;

        double rawInput = 0.0;
        if (Math.abs(stickInput) > TURRET_MANUAL_DEADBAND) {
            double scaled = (Math.abs(stickInput) - TURRET_MANUAL_DEADBAND)
                    / (1.0 - TURRET_MANUAL_DEADBAND);
            rawInput = Math.copySign(scaled * scaled, stickInput); // quadratic curve for fine aim
        }

        // Low-pass filter stick input to remove jitter
        smoothedStickInput += TURRET_SMOOTHING_ALPHA * (rawInput - smoothedStickInput);

        currentTurretPosition += smoothedStickInput * TURRET_MANUAL_SPEED_PER_SEC * dtSec;
        currentTurretPosition = Math.max(0.0, Math.min(1.0, currentTurretPosition));

        if (Math.abs(currentTurretPosition - lastWrittenTurretPosition) >= TURRET_MIN_WRITE_DELTA) {
            turret.setPosition(currentTurretPosition);
            lastWrittenTurretPosition = currentTurretPosition;
        }
        return currentTurretPosition;
    }

    public double aimTurretAtTarget() {
        double robotX = getRobotX();
        double robotY = getRobotY();
        double robotHeading = getHeading();

        double targetY = (robotY < 70.0) ? TARGET_Y_LOW_X : TARGET_Y_HIGH_X;
        double dx = TARGET_X - robotX;
        double dy = targetY - robotY;
        double angleToTarget = Math.atan2(dy, dx);

        double relativeAngle = angleToTarget - robotHeading + TURRET_ZERO_OFFSET;
        relativeAngle = Math.atan2(Math.sin(relativeAngle), Math.cos(relativeAngle));

        double turretPosition = SERVO_CENTER - (relativeAngle / SERVO_RANGE);
        turretPosition = Math.max(0.0, Math.min(1.0, turretPosition));
        currentTurretPosition = turretPosition;
        lastWrittenTurretPosition = turretPosition;
        resetTurretManualState();
        turret.setPosition(turretPosition);
        return turretPosition;
    }

    public double setShooterTargetRpm(boolean enabled, double targetRpm, double voltageScale) {
        if (!enabled || targetRpm <= 0.0) {
            stopShooterHard();
            return 0.0;
        }

        setShooterMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double motorTargetRpm = targetRpm * SHOOTER_GEAR_RATIO;
        double baseTicksPerSec = motorTargetRpm * TICKS_PER_REV / 60.0;
        double commandedVelocity = baseTicksPerSec * voltageScale;
        shooter.setVelocity(commandedVelocity);
        return commandedVelocity;
    }

    public void stopShooterHard() {
        setShooterMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setVelocity(0.0);
        shooter.setPower(0.0);
    }

    private void setShooterMode(DcMotor.RunMode mode) {
        if (appliedShooterMode != mode) {
            shooter.setMode(mode);
            appliedShooterMode = mode;
        }
    }

    public double getShooterVelocity() {
        return shooter.getVelocity();
    }

    public double getRawShooterRpm() {
        return Math.abs(getShooterVelocity()) / TICKS_PER_REV * 60.0 / SHOOTER_GEAR_RATIO;
    }

    public double getCalibratedShooterRpm() {
        return getRawShooterRpm() / RPM_CALIBRATION_SCALE;
    }

    public double getShooterPower() {
        return shooter.getPower();
    }

    public double getShooterCurrentAmps() {
        return shooter.getCurrent(CurrentUnit.AMPS);
    }

    public String getShooterConnectionInfo() {
        return shooter.getConnectionInfo();
    }

    public int getShooterPortNumber() {
        return shooter.getPortNumber();
    }

    public String getShooterMotorTypeName() {
        return shooter.getMotorType().getName();
    }

    public int getShooterPosition() {
        return shooter.getCurrentPosition();
    }
}