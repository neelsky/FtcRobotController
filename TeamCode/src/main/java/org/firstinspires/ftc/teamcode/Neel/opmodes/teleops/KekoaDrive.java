package org.firstinspires.ftc.teamcode.Neel.opmodes.teleops;

public abstract class KekoaDrive extends DefaultDrive {
    public static double STRAFE_BOOST = 1.1;
    private double forwardHeadingRad = 0;

    @Override
    public void opInit() {
        super.opInit();
        // because we normally start with intake (front) facing drive team,
        // so set the opposite as zero.
        forwardHeadingRad = -robot.getFieldHeadingRad();
    }

    @Override
    public void drive() {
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

}
