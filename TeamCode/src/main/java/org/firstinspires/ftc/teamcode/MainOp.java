package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.cybersalam.hardware.MecanumDrive;

@TeleOp(name = "mainop")
public class MainOp extends LinearOpMode {

    private DcMotor intakeMotor;
    private DcMotorEx shooterMotor;
    private Servo intakeServo1;
    private DcMotor transferMotor;

    private static final double TRANSFER_STEP = 90.0 / 180.0;
    private double intakePower = 0;
    private double shooterPower = 0;
    private double transferPower = 0;

    private boolean previousDpadRight = false;
    private boolean previousDpadLeft = false;
    private boolean previousGamepad1DpadUp = false;
    private boolean previousGamepad1DpadDown = false;
    private boolean IS_SHOOTING = false;

    public int LAUNCHER_TARGET_VELOCITY = 1250;
    public final int LAUNCHER_MIN_VELOCITY = 1200;

    @Override
    public void runOpMode() {
        initHardware();

        MecanumDrive drive = new MecanumDrive();

        intakeServo1.setDirection(Servo.Direction.FORWARD);

        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeServo1.setPosition(90.0 / 300.0);

        drive.init(hardwareMap,true);

        waitForStart();

        try {
            while (opModeIsActive()) {
                if (IS_SHOOTING) {
                    shooterMotor.setVelocity(LAUNCHER_TARGET_VELOCITY);
                }

                if (!IS_SHOOTING) {
                    shooterMotor.setVelocity(0);
                }

                readControls();
                applyOutputs();

                double forward = gamepad1.right_trigger - gamepad1.left_trigger;
                double strafe = gamepad1.left_stick_x;
                double rotate = gamepad1.right_stick_x;

                drive.drive(forward, strafe, rotate);

                if (gamepad2.square) {
                    transferMotor.setPower(0.4);
                }

                if (!gamepad2.square) {
                    transferMotor.setPower(0);
                }

                telemetry.addData("Intake power", intakePower);
                telemetry.addData("servo position", intakeServo1.getPosition());
                telemetry.addData("Shooter power", shooterPower);
                telemetry.addData("Transfer Power", transferPower);
                telemetry.addData("Shooter Velocity", shooterMotor.getVelocity());
                telemetry.addData("Shooter Target Velocity", LAUNCHER_TARGET_VELOCITY);
                telemetry.update();
                shooterMotor.setVelocity(LAUNCHER_TARGET_VELOCITY);
            }
        } finally {
            stopAll();
        }
    }

    private void initHardware() {
        intakeMotor = hardwareMap.get(
                DcMotor.class, "intakeMotor");
        shooterMotor = hardwareMap.get(
                DcMotorEx.class, "shooterMotor");
        transferMotor = hardwareMap.get(
                DcMotor.class, "transferMotor");

        intakeServo1 = hardwareMap.get(
                Servo.class, "intakeServo1");


        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        stopAll();
    }

    private void readControls() {
        if (gamepad2.circle) {
            intakePower = 0;
            transferMotor.setPower(0);
            shooterMotor.setPower(0);
            intakeMotor.setPower(0);
        } else if (gamepad2.cross) {
            intakePower = 1;
        }

        if (gamepad2.dpad_down) {
            IS_SHOOTING = false;
        }

        if (gamepad2.dpad_up) {
            IS_SHOOTING = true;
        }

        if (gamepad2.right_bumper) {
            intakeServo1.setPosition(200.0 / 300.0);
        }

        if (gamepad2.left_bumper) {
            intakeServo1.setPosition(90.0 / 300.0);
        }

        boolean currentGamepad1DpadUp = gamepad1.dpad_up;
        boolean currentGamepad1DpadDown = gamepad1.dpad_down;

        if (currentGamepad1DpadUp && !previousGamepad1DpadUp) {
            LAUNCHER_TARGET_VELOCITY += 50;
        }

        if (currentGamepad1DpadDown && !previousGamepad1DpadDown) {
            LAUNCHER_TARGET_VELOCITY -= 50;
        }

        previousGamepad1DpadUp = currentGamepad1DpadUp;
        previousGamepad1DpadDown = currentGamepad1DpadDown;

        boolean rightPressed =
                gamepad2.dpad_right && !previousDpadRight;
        boolean leftPressed =
                gamepad2.dpad_left && !previousDpadLeft;

        if (gamepad2.triangle) {
            transferMotor.setPower(-0.5);
            intakeMotor.setPower(-0.5);
        }

        previousDpadRight = gamepad2.dpad_right;
        previousDpadLeft = gamepad2.dpad_left;
    }
    private void applyOutputs() {
        setIntake(intakePower);
//        shooterMotor.setPower(shooterPower);
    }

    private void setIntake(double power) {
        intakeMotor.setPower(power);
    }

    private void stopAll() {
        setIntake(0);
        shooterMotor.setPower(0);
    }
}