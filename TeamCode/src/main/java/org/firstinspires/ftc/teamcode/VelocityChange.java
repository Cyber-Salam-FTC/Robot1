package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedropathing.Constants;

@TeleOp
public class VelocityChange extends LinearOpMode {
    private static final double CELL_A_X = 72, CELL_A_Y = 81.4;
    private static final double CELL_B_X = 72, CELL_B_Y = 62.6;
    private static final double START_X = 72, START_Y = 9, START_HEADING = 90;

    private static final double SHOOTER_ANGLE = Math.toRadians(82);
    private static final double TARGET_HEIGHT = 59.5;
    private static final double SHOOTER_HEIGHT = 14;
    private static final double KNOWN_DISTANCE = 48;
    private static final double KNOWN_VELOCITY = 1200;
    private static final double MIN_DISTANCE = 24, MAX_DISTANCE = 120;

    private Follower follower;
    private DcMotorEx shooter;

    @Override
    public void runOpMode() {
        follower = Constants.createFollower(hardwareMap);
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        boolean cellBUp = false;

        waitForStart();
        if (isStopRequested()) return;

        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING)));

        while (opModeIsActive()) {
            follower.manual(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x
            );
            follower.update();

            if (gamepad1.aWasPressed()) cellBUp = !cellBUp;

            Pose pose = follower.pose();
            double goalX = cellBUp ? CELL_B_X : CELL_A_X;
            double goalY = cellBUp ? CELL_B_Y : CELL_A_Y;
            double distance = Math.hypot(goalX - pose.x(), goalY - pose.y());

            double target = gamepad1.right_bumper ? velocityFor(distance) : 0;
            shooter.setVelocity(target);

            telemetry.addData("X / Y", "%.1f / %.1f", pose.x(), pose.y());
            telemetry.addData("Cell", cellBUp ? "B" : "A");
            telemetry.addData("Distance", "%.1f in", distance);
            telemetry.addData("Target / actual", "%.0f / %.0f", target, shooter.getVelocity());
            telemetry.update();
        }
    }

    private double velocityFor(double distance) {
        double d = Range.clip(distance, MIN_DISTANCE, MAX_DISTANCE);
        return KNOWN_VELOCITY * Math.sqrt(trajectory(d) / trajectory(KNOWN_DISTANCE));
    }

    private double trajectory(double distance) {
        double rise = TARGET_HEIGHT - SHOOTER_HEIGHT;
        return distance * distance / (distance * Math.tan(SHOOTER_ANGLE) - rise);
    }
}