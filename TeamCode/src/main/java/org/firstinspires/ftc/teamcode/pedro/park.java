package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "Park Autonomy", group = "Pedro")
public class park extends OpMode {

    private Follower follower;

    private static final double START_HEADING_DEG = 90.0;
    private static final Pose START_POSE = new Pose(15.0, 135.0, Math.toRadians(START_HEADING_DEG));
    private static final Pose PARK_POSE = new Pose(10.0, 120.0, Math.toRadians(START_HEADING_DEG));

    private static final double KP_XY = 0.08;
    private static final double KP_HEADING = 0.8;
    private static final double MAX_POWER = 0.40;
    private static final double ARRIVAL_TOLERANCE_IN = 1.0;

    private boolean parked = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        telemetry.addLine("Park Autonomy Ready");
        telemetry.addData("Start", "(15.0, 135.0, %.0f°)", START_HEADING_DEG);
        telemetry.addData("Target", "(10.0, 115.0, %.0f°)", START_HEADING_DEG);
        telemetry.update();
    }

    @Override
    public void start() {
        parked = false;
    }

    @Override
    public void loop() {
        follower.update();

        Pose current = follower.pose();
        double dx = PARK_POSE.x() - current.x();
        double dy = PARK_POSE.y() - current.y();
        double dist = Math.hypot(dx, dy);
        double headingError = wrapAngle(PARK_POSE.heading() - current.heading());

        if (dist <= ARRIVAL_TOLERANCE_IN) {
            parked = true;
        }

        if (parked) {
            follower.hold(PARK_POSE);
        } else {
            double h = current.heading();
            double fieldX = clamp(dx * KP_XY, -MAX_POWER, MAX_POWER);
            double fieldY = clamp(dy * KP_XY, -MAX_POWER, MAX_POWER);

            double robotForward = fieldX * Math.cos(h) + fieldY * Math.sin(h);
            double robotStrafe = -fieldX * Math.sin(h) + fieldY * Math.cos(h);
            double turn = clamp(headingError * KP_HEADING, -MAX_POWER, MAX_POWER);

            follower.manual(robotForward, robotStrafe, turn);
        }

        telemetry.addData("Status", parked ? "PARKED (HOLD)" : "DRIVING");
        telemetry.addData("Pose", "(%.2f, %.2f, %.1f°)",
                current.x(), current.y(), Math.toDegrees(current.heading()));
        telemetry.addData("Delta to Target", "(dx=%.2f, dy=%.2f, dist=%.2f)", dx, dy, dist);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
    }

    private static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

    private static double wrapAngle(double angleRad) {
        return Math.atan2(Math.sin(angleRad), Math.cos(angleRad));
    }
}