package org.firstinspires.ftc.teamcode.Neel.opmodes.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;
import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.Intake;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.RobotContainer;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret.Shooter;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.Transfer;
import org.firstinspires.ftc.teamcode.Neel.subsystems.StatusLight;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret.Turret;

@TeleOp(name = "Field Centric Drive", group = "Glitch")
public class KekoaDrive extends LinearOpMode {
    public static double STRAFE_BOOST = 1.1;
    public static boolean ALWAYS_REV = true;
    private RobotContainer robot;

    private double shotMultiplier = 1.0;
    private boolean multUpWas = false;
    private boolean multDownWas = false;
    private boolean intakePulling = false;
    private double forwardHeadingRad = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry.setMsTransmissionInterval(11);
        robot = new RobotContainer(hardwareMap, Alliance.BLUE);

        while (opModeInInit()) {
//            aim.initLoop(gamepad1.x, gamepad1.b, gamepad1.back);
            Turret.TURRET_HIGHER_IS_LEFT = Turret.TURRET_HIGHER_IS_LEFT;
            robot.light.update();
            telemetry.addLine("KEKOA DRIVE: field oriented. Gamepad 1 Y = forward is the way the robot faces now.");
            telemetry.update();
        }


        forwardHeadingRad = robot.getFieldHeadingRad();
        while (opModeIsActive()) {
            robot.update();

            runMultiplierButtons();

            if (gamepad2.right_trigger > 0.1) {
                robot.shooter.start();
            } else {
                robot.shooter.stop();
            }

            if (gamepad2.left_trigger > 0.1) {
                robot.transfer.forceFeed();
            } else {
                robot.transfer.runBackward();
            }

            if (gamepad1.y) {
                forwardHeadingRad = robot.getFieldHeadingRad();
            }
            driveFieldOriented();
            runIntakeButtons();

            if (gamepad1.right_bumper) {
                robot.shooter.stop();
                robot.transfer.stop();
                robot.intake.setIntake(0);
            }

            if (gamepad1.y) {
                robot.follower.setPose(FieldMap.LEFT_CORNER_POSE);
            }
            if (gamepad1.a) {
                robot.follower.setPose(FieldMap.RIGHT_CORNER_POSE);
            }

            robot.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.stop();
    }

    private void driveFieldOriented() {
        double forward = -gamepad1.left_stick_y;
        double right = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;
        double theta = robot.getFieldHeadingRad() - forwardHeadingRad;
        double cos = Math.cos(theta);
        double sin = Math.sin(theta);
        double robotForward = forward * cos - right * sin;
        double robotRight = forward * sin + right * cos;
        robot.drivetrain.drive(robotForward, robotRight * STRAFE_BOOST, turn);
    }

    private static double wrap(double radians) {
        while (radians > Math.PI) radians -= 2 * Math.PI;
        while (radians <= -Math.PI) radians += 2 * Math.PI;
        return radians;
    }

    private void runMultiplierButtons() {
        if (gamepad2.dpad_up && !multUpWas) {
            shotMultiplier = Math.min(OdometryTurretShooting.MULTIPLIER_MAX, shotMultiplier + OdometryTurretShooting.MULTIPLIER_STEP);
        }
        if (gamepad2.dpad_down && !multDownWas) {
            shotMultiplier = Math.max(OdometryTurretShooting.MULTIPLIER_MIN, shotMultiplier - OdometryTurretShooting.MULTIPLIER_STEP);
        }
        if (gamepad2.a) {
            shotMultiplier = 1.0;
        }
        multUpWas = gamepad2.dpad_up;
        multDownWas = gamepad2.dpad_down;
    }


    private void runIntakeButtons() {
        if (gamepad1.dpad_up) {
            robot.intake.start();
        }
        if (gamepad1.dpad_down) {
            robot.intake.reverse();
        }
        if (gamepad1.dpad_left) {
            robot.intake.stop();
        }
        if (gamepad2.dpad_right) {
            robot.intake.flowerUp();
        }
        if (gamepad2.dpad_left) {
            robot.intake.flowerDown();
        }
    }
}
