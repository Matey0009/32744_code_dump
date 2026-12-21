package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import java.util.List;

@TeleOp(name = "stm", group = "pedro")
public class PidfTunner extends LinearOpMode {

    private DcMotorEx shooter;
    private List<LynxModule> hubs;

    private static final double TARGET_RPM = 3500.0;
    private static final double RPM_TOLERANCE = 300.0;
    private static final double SETTLE_HOLD_SEC = 0.25;
    private static final double OVERSHOOT_PENALTY_RPM = 200.0;

    private static final double STOP_THRESHOLD_RPM = 250.0;
    private static final double RECOVERY_TIMEOUT = 8.0;
    private static final double STOP_TIMEOUT = 12.0;

    private static final int MAX_ITERATIONS = 6;
    private static final double INITIAL_STEP_RATIO = 0.20;
    private static final double MIN_STEP_RATIO = 0.02;

    private static final double TICKS_PER_REV = 28.0;
    private static final double SHOOTER_GEAR_RATIO = 1.0;

    private double targetTicksPerSec;
    private PIDFCoefficients bestPIDF;
    private double bestScore = Double.POSITIVE_INFINITY;
    private double bestRecoveryTime = Double.POSITIVE_INFINITY;

    @Override
    public void runOpMode() {
        shooter = hardwareMap.get(DcMotorEx.class, "shm");
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Match your shooter's physical direction and coasting behavior.
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        targetTicksPerSec = (TARGET_RPM * SHOOTER_GEAR_RATIO) / 60.0 * TICKS_PER_REV;

        PIDFCoefficients initial = shooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        // Zero I to prevent integral windup/overshoot on flywheels.
        bestPIDF = new PIDFCoefficients(initial.p, 0.0, initial.d, initial.f);

        telemetry.addLine("SHOOTER PIDF AUTO TUNER (DIAGNOSTIC + SETTLE)");
        telemetry.addData("Target RPM", TARGET_RPM);
        telemetry.addData("Target Ticks/Sec", "%.1f", targetTicksPerSec);
        telemetry.addData("Initial P/I/D/F", "%.3f / %.3f / %.3f / %.3f",
                bestPIDF.p, bestPIDF.i, bestPIDF.d, bestPIDF.f);
        telemetry.addLine("Press START to begin tuning");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        try {
            EvalResult base = evaluateCandidate(bestPIDF, "INIT");
            if (!Double.isFinite(base.score)) {
                telemetry.addLine("Initial test failed: " + base.failReason);
                telemetry.addData("Last Pos", shooter.getCurrentPosition());
                telemetry.addData("Last Raw Vel", "%.1f", shooter.getVelocity());
                telemetry.update();
                sleep(5000);
                return;
            }
            bestScore = base.score;
            bestRecoveryTime = base.settleTime;

            double[] stepRatio = {INITIAL_STEP_RATIO, INITIAL_STEP_RATIO, INITIAL_STEP_RATIO};

            for (int iter = 0; iter < MAX_ITERATIONS && opModeIsActive(); iter++) {
                boolean improved = false;

                double[] baseVals = {bestPIDF.p, bestPIDF.d, bestPIDF.f};
                for (int idx = 0; idx < 3 && opModeIsActive(); idx++) {
                    double step = Math.max(Math.abs(baseVals[idx]) * stepRatio[idx],
                            idx == 2 ? 0.25 : 0.05);

                    double[] candVals = {bestPIDF.p, bestPIDF.d, bestPIDF.f};

                    // Lower
                    double[] low = candVals.clone();
                    low[idx] = Math.max(0.0, low[idx] - step);
                    PIDFCoefficients lowPid = new PIDFCoefficients(low[0], 0.0, low[1], low[2]);
                    EvalResult lowRes = evaluateCandidate(lowPid, "LOW_" + idx);
                    if (lowRes.score < bestScore) {
                        bestScore = lowRes.score;
                        bestRecoveryTime = lowRes.settleTime;
                        bestPIDF = lowPid;
                        improved = true;
                    }

                    if (!opModeIsActive()) break;

                    // Upper
                    double[] high = {bestPIDF.p, bestPIDF.d, bestPIDF.f};
                    high[idx] = high[idx] + step;
                    PIDFCoefficients highPid = new PIDFCoefficients(high[0], 0.0, high[1], high[2]);
                    EvalResult highRes = evaluateCandidate(highPid, "HIGH_" + idx);
                    if (highRes.score < bestScore) {
                        bestScore = highRes.score;
                        bestRecoveryTime = highRes.settleTime;
                        bestPIDF = highPid;
                        improved = true;
                    }

                    applyPIDF(bestPIDF);
                    telemetry.addData("Iter", "%d/%d", iter + 1, MAX_ITERATIONS);
                    telemetry.addData("Best Score", "%.3f", bestScore);
                    telemetry.addData("Best Settle", "%.3f s", bestRecoveryTime);
                    telemetry.addData("Best P/D/F", "%.3f / %.3f / %.3f",
                            bestPIDF.p, bestPIDF.d, bestPIDF.f);
                    telemetry.update();
                }

                for (int i = 0; i < 3; i++) {
                    stepRatio[i] *= 0.65;
                }
                if (!improved && stepRatio[0] < MIN_STEP_RATIO && stepRatio[2] < MIN_STEP_RATIO) {
                    break;
                }
            }

            applyPIDF(bestPIDF);
            telemetry.clearAll();
            telemetry.addLine("TUNING COMPLETE");
            telemetry.addData("Best Score", "%.3f", bestScore);
            telemetry.addData("Best Settle Time", "%.3f s", bestRecoveryTime);
            telemetry.addData("Best P", bestPIDF.p);
            telemetry.addData("Best I", bestPIDF.i);
            telemetry.addData("Best D", bestPIDF.d);
            telemetry.addData("Best F", bestPIDF.f);
            telemetry.addLine("Copy these P, I=0, D, F into your shooter config.");
            telemetry.update();

            while (opModeIsActive()) {
                idle();
            }
        } finally {
            shooter.setVelocity(0);
            shooter.setPower(0);
        }
    }

    private void applyPIDF(PIDFCoefficients pidf) {
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    private EvalResult evaluateCandidate(PIDFCoefficients pidf, String tag) {
        applyPIDF(pidf);

        // Stop and let flywheel spin down.
        shooter.setVelocity(0);
        shooter.setPower(0);

        long stopStart = System.nanoTime();
        long lowSince = 0;
        while (opModeIsActive()) {
            clearBulkCaches();
            double rpm = getCurrentRpm();
            double elapsedStop = (System.nanoTime() - stopStart) / 1e9;

            if (rpm <= STOP_THRESHOLD_RPM) {
                if (lowSince == 0) lowSince = System.nanoTime();
                if ((System.nanoTime() - lowSince) / 1e9 >= 0.15) break;
            } else {
                lowSince = 0;
            }

            if (elapsedStop > STOP_TIMEOUT) {
                return EvalResult.invalid(String.format(
                        "%s STOP_TIMEOUT (last=%.0f RPM)", tag, rpm));
            }

            telemetry.addData("Tag", tag);
            telemetry.addData("Phase", "Stopping");
            telemetry.addData("RPM", "%.0f", rpm);
            telemetry.addData("Stop Elapsed", "%.2f s", elapsedStop);
            telemetry.update();
            sleep(10);
        }
        if (!opModeIsActive()) {
            return EvalResult.invalid(tag + " INACTIVE_STOP");
        }

        // Accelerate to target and measure settled recovery + overshoot.
        long startNs = System.nanoTime();
        long inBandSince = 0;
        double peakRpm = 0.0;
        double lastRpm = 0.0;
        double settledTime = Double.POSITIVE_INFINITY;

        shooter.setVelocity(targetTicksPerSec);

        while (opModeIsActive()) {
            clearBulkCaches();
            long nowNs = System.nanoTime();
            double elapsed = (nowNs - startNs) / 1e9;
            double rpm = getCurrentRpm();
            lastRpm = rpm;
            if (rpm > peakRpm) peakRpm = rpm;

            boolean inBand = Math.abs(rpm - TARGET_RPM) <= RPM_TOLERANCE;
            if (inBand) {
                if (inBandSince == 0) inBandSince = nowNs;
                double held = (nowNs - inBandSince) / 1e9;
                if (held >= SETTLE_HOLD_SEC) {
                    settledTime = elapsed - SETTLE_HOLD_SEC;
                    break;
                }
            } else {
                inBandSince = 0;
            }

            if (elapsed >= RECOVERY_TIMEOUT) {
                return EvalResult.invalid(String.format(
                        "%s REC_TIMEOUT (peak=%.0f, last=%.0f)", tag, peakRpm, lastRpm));
            }

            telemetry.addData("Tag", tag);
            telemetry.addData("Phase", "Accelerating");
            telemetry.addData("RPM", "%.0f", rpm);
            telemetry.addData("Peak RPM", "%.0f", peakRpm);
            telemetry.addData("Elapsed", "%.2f s", elapsed);
            telemetry.update();
            sleep(10);
        }

        if (!opModeIsActive()) {
            return EvalResult.invalid(tag + " INACTIVE_REC");
        }

        if (!Double.isFinite(settledTime)) {
            return EvalResult.invalid(tag + " NO_SETTLE");
        }

        double overshoot = Math.max(0.0, peakRpm - (TARGET_RPM + OVERSHOOT_PENALTY_RPM));
        double score = settledTime + (overshoot / 250.0);
        return new EvalResult(score, settledTime, null);
    }

    private double getCurrentRpm() {
        double ticksPerSec = Math.abs(shooter.getVelocity());
        return (ticksPerSec / TICKS_PER_REV) * 60.0 / SHOOTER_GEAR_RATIO;
    }

    private void clearBulkCaches() {
        if (hubs == null) return;
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    private static final class EvalResult {
        final double score;
        final double settleTime;
        final String failReason;

        EvalResult(double score, double settleTime, String failReason) {
            this.score = score;
            this.settleTime = settleTime;
            this.failReason = failReason;
        }

        static EvalResult invalid(String reason) {
            return new EvalResult(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, reason);
        }
    }
}