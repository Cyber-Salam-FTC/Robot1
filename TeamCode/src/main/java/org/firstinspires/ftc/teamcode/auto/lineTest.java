package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedropathing.Constants;

import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Forward Run")
public class lineTest extends OpMode {

    private Follower follower;
    private Path forwardPath;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(0, 0, 90);
    private final Pose endPose = p.of(0, 10, 90);

    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime waitTimer = new ElapsedTime();

    private String status = "Initialized";
    private boolean pathStarted = false;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(startPose);

        forwardPath = line(startPose, endPose)
                .linear(startPose, endPose);

        telemetry.addData("Status", status);
        telemetry.addLine("Will wait 25s, then move forward.");
    }

    @Override
    public void start() {
        timer.reset();
        waitTimer.reset();
        pathStarted = false;
        status = "Waiting";
    }

    @Override
    public void loop() {
        if (gamepad1.b) {
            status = "Aborted";
            requestOpModeStop();
            return;
        }

        if (timer.seconds() > 30.0) {
            status = "Timed out";
            requestOpModeStop();
            return;
        }

        follower.update();

        if (!pathStarted && waitTimer.milliseconds() >= 25000) {
            status = "Following";
            follower.follow(forwardPath);
            pathStarted = true;
        }

        if (pathStarted && !follower.isBusy()) {
            status = "Finished";
            requestOpModeStop();
            return;
        }

        telemetry.addData("Status", status);
        telemetry.addData("Wait Time (s)", "%.1f", waitTimer.seconds());
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Total Time (s)", "%.2f", timer.seconds());
        telemetry.addLine("Press B or STOP to abort.");
        telemetry.update();
    }
}