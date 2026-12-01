package org.firstinspires.ftc.teamcode.Neel.opmodes.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;
import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.RobotContainer;

public abstract class DefaultDrive extends LinearOpMode {
    protected abstract Alliance alliance();
    public static double MULTIPLIER_STEP = 0.02;
    public static double MULTIPLIER_MIN = 0.5;
    public static double MULTIPLIER_MAX = 1.5;

    protected RobotContainer robot;
    protected double shotMultiplier = 1.0;
    protected boolean multUpWas = false;
    protected boolean multDownWas = false;

    public void opInit() {
        //            aim.initLoop(gamepad1.x, gamepad1.b, gamepad1.back);
        robot.light.update();
        telemetry.update();
    }
    @Override
    public void runOpMode() throws InterruptedException {
        telemetry.setMsTransmissionInterval(11);
        robot = new RobotContainer(hardwareMap, alliance());

        while (opModeInInit()) {
            opInit();
        }

//        aim.start();
        while (opModeIsActive()) {
            robot.update();

            runMultiplierButtons();

            boolean shooting = gamepad2.right_trigger > 0.1;
            if (shooting) {
                robot.shooter.start();
            } else {
                robot.shooter.stop();
            }

            if (gamepad2.left_trigger > 0.1) {
                robot.transfer.forceFeed();
            } else if (shooting) {
                robot.transfer.runTriggerFeed(robot.shooter, true, robot.turret.isAimed());
                if (robot.transfer.isFeeding()) {
                    robot.intake.reverse();
                }
            } else {
                robot.transfer.runBackward();
            }

            drive();
            runIntakeButtons();

            if (gamepad1.right_bumper) {
                robot.shooter.stop();
                robot.transfer.stop();
                robot.intake.setIntake(0);
            }

            if (gamepad1.y) {
                robot.follower.setPose(FieldMap.LEFT_CORNER_RESET_POSE);
            }
            if (gamepad1.a) {
                robot.follower.setPose(FieldMap.RIGHT_CORNER_RESET_POSE);
            }

            robot.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.stop();
    }


    private void runMultiplierButtons() {
        if (gamepad2.dpad_up && !multUpWas) {
            shotMultiplier = Math.min(MULTIPLIER_MAX, shotMultiplier + MULTIPLIER_STEP);
        }
        if (gamepad2.dpad_down && !multDownWas) {
            shotMultiplier = Math.max(MULTIPLIER_MIN, shotMultiplier - MULTIPLIER_STEP);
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

    public void drive() {
        robot.drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, gamepad1.right_stick_x);
    }
}
