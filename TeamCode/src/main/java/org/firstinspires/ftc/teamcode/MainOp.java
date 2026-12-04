// Zidan Harb - 11/28/2026

package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.cybersalam.hardware.MecanumDrive;
import org.firstinspires.ftc.teamcode.information.PoseStorage;
import org.firstinspires.ftc.teamcode.pedropathing.Constants;

@TeleOp(name = "mainop")
public class MainOp extends LinearOpMode {
    public int LAUNCHER_TARGET_VELOCITY = 1250;
    public int LAUNCHER_MIN_VELOCITY = 1200;

    DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
    DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
    DcMotor transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");

    @Override
    public void runOpMode() {

        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        boolean IS_SHOOTING = false;

        MecanumDrive drive = new MecanumDrive();

        PoseFactory p = PoseFactory.degrees();

        drive.init(hardwareMap, true);

        Follower follower = Constants.createFollower(hardwareMap);
//        starting position in teleop (from auto)
        follower.setPose(PoseStorage.lastPose);

        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,new PIDFCoefficients(40, 0, 0, 12.5));

        waitForStart();

        try {
            while (opModeIsActive()){
                follower.update();

                PoseStorage.lastPose = follower.pose();

                if (IS_SHOOTING) setVelocityPower(LAUNCHER_TARGET_VELOCITY, VelocityUnit.TPS);

                if (!IS_SHOOTING) setVelocityPower(0, VelocityUnit.TPS);

                double forward = gamepad1.right_trigger - gamepad1.left_trigger;
                double strafe = gamepad1.left_stick_x;
                double rotate = gamepad1.right_stick_x;

//                drive.drive(forward, strafe, rotate);

                if (gamepad2.circle) {
                    intakeMotor.setPower(0);
                    transferMotor.setPower(0);
                }

                if (gamepad2.cross) {
                    intakeMotor.setPower(1);
                }

                double transferPower = 0;

                if (gamepad2.square && shooterMotor.getVelocity() > LAUNCHER_MIN_VELOCITY) {
                    transferPower = 1;
                }

                if (gamepad2.dpad_down) {
                    IS_SHOOTING = false;
                }

                if (gamepad2.dpad_up) {
                    IS_SHOOTING = true;
                }

                if (gamepad1.cross) {
//                    red shooting position I
                    follower.setPose(p.of(57, 8, 90));
                }

                if (gamepad1.circle) {
//                    red shooting position II
                    follower.setPose(p.of(57, 136, -90));
                }

                if (gamepad1.square) {
//                    red parking position
                    follower.setPose(p.of(8, 120, 90));
                }

                if (gamepad1.dpad_up) {
                    LAUNCHER_TARGET_VELOCITY += 50;
                    setVelocityPower(LAUNCHER_TARGET_VELOCITY, VelocityUnit.TPS);
                }

                if (gamepad1.dpad_down) {
                    LAUNCHER_TARGET_VELOCITY -= 50;
                    setVelocityPower(LAUNCHER_TARGET_VELOCITY, VelocityUnit.TPS);
                }

                telemetry.addData("Intake power", intakeMotor.getPower());
                telemetry.addData("shooter velocity (rpm)", tpsToRpm(shooterMotor.getVelocity()));
                telemetry.addData("shooter velocity (tps)", shooterMotor.getVelocity());
                telemetry.update();
                transferMotor.setPower(transferPower);
            }
        } finally {
            stopAll();
            requestOpModeStop();
        }
    }

    double tpsToRpm(double tps) {
        double TICKS_PER_REV = 28.0;
        return (tps / TICKS_PER_REV) * 60.0;
    }

    double RpmToTps(double rpm) {
        final double TICKS_PER_REV = 28.0;
        return (rpm / 60.0) * TICKS_PER_REV;
    }

    public enum VelocityUnit {
        TPS,
        RPM
    }

    public void setVelocityPower(double value) {
        value = value;
        setVelocityPower(value, VelocityUnit.TPS);
    }

    public void setVelocityPower(double value, VelocityUnit unit) {
        if (unit == VelocityUnit.RPM) {
            shooterMotor.setVelocity(RpmToTps(value));
        } else {
            shooterMotor.setVelocity(value);
        }
    }

    public void stopAll() {
        setVelocityPower(0, VelocityUnit.TPS);
        transferMotor.setPower(0);
        intakeMotor.setPower(0);
    }
}
