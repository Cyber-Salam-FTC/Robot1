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
    private static final double HIVE_SPACING_X = 24;

    private static final Pose START  = new Pose(72, 9, Math.toRadians(90));
    private static final Pose CELL_A = new Pose(72, 81.4, 0);
    private static final Pose CELL_B = new Pose(72, 62.6, 0);
    private static final Pose CELL_C = new Pose(CELL_A.x() + HIVE_SPACING_X, CELL_A.y(), 0);
    private static final Pose CELL_D = new Pose(CELL_B.x() + HIVE_SPACING_X, CELL_B.y(), 0);

    private static final double[] DIST_TABLE = { 24,   36,   48,   60,   72,   84,   96,  108,  120 };
    private static final double[] VEL_TABLE  = { 922, 1067, 1200, 1321, 1433, 1538, 1635, 1728, 1816 };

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
        boolean hive2 = false;

        waitForStart();
        if (isStopRequested()) return;

        follower.setPose(START);

        while (opModeIsActive()) {
            follower.manual(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x
            );
            follower.update();

            if (gamepad1.aWasPressed()) cellBUp = !cellBUp;
            if (gamepad1.bWasPressed()) hive2 = !hive2;

            Pose pose = follower.pose();
            Pose goal = hive2 ? (cellBUp ? CELL_D : CELL_C)
                    : (cellBUp ? CELL_B : CELL_A);
            double distance = distanceBetween(pose, goal);

            double target = gamepad1.right_bumper ? velocityFor(distance) : 0;
            shooter.setVelocity(target);

            telemetry.addData("X / Y / H", "%.1f / %.1f / %.1f°",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Cell", (hive2 ? "Hive 2 " : "Hive 1 ") + (cellBUp ? "B" : "A"));
            telemetry.addData("Goal", "%.1f / %.1f", goal.x(), goal.y());
            telemetry.addData("Distance", "%.1f in", distance);
            telemetry.addData("Target / actual", "%.0f / %.0f", target, shooter.getVelocity());
            telemetry.update();
        }
    }

    private static double distanceBetween(Pose a, Pose b) {
        return Math.hypot(b.x() - a.x(), b.y() - a.y());
    }

    private double velocityFor(double distance) {
        double d = Range.clip(distance, DIST_TABLE[0], DIST_TABLE[DIST_TABLE.length - 1]);
        for (int i = 0; i < DIST_TABLE.length - 1; i++) {
            if (d <= DIST_TABLE[i + 1]) {
                double t = (d - DIST_TABLE[i]) / (DIST_TABLE[i + 1] - DIST_TABLE[i]);
                return VEL_TABLE[i] + t * (VEL_TABLE[i + 1] - VEL_TABLE[i]);
            }
        }
        return VEL_TABLE[VEL_TABLE.length - 1];
    }


    private double trajectory(double distance) {
        double rise = TARGET_HEIGHT - SHOOTER_HEIGHT;
        return distance * distance / (distance * Math.tan(SHOOTER_ANGLE) - rise);
    }
}