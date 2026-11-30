package org.firstinspires.ftc.teamcode.Neel.opmodes.testers;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Flywheel Test", group = "Glitch")
public class FlywheelTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        double power = 0;
        double topSpeed = 0;

        telemetry.addLine("FLYWHEEL TEST: only the flywheel motor runs, nothing else.");
        telemetry.addLine("A = full power, B = half power, X = off, Y = reset top speed");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) {
                power = 1.0;
            }
            if (gamepad1.b) {
                power = 0.5;
            }
            if (gamepad1.x) {
                power = 0;
            }
            if (gamepad1.y) {
                topSpeed = 0;
            }
            outtake.setPower(power);
            double velocity = Math.abs(outtake.getVelocity());
            topSpeed = Math.max(topSpeed, velocity);

            telemetry.addData("power sent", "%.2f", power);
            telemetry.addData("motor reports", "mode %s | power %.2f", outtake.getMode(), outtake.getPower());
            telemetry.addData("velocity", "%.0f   (top %.0f)", velocity, topSpeed);
            telemetry.addData("current", "%.1f A", outtake.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("battery", "%.2f V", battery.getVoltage());
            telemetry.addLine("Full power with no balls should go far past 500.");
            telemetry.addLine("If full power still stops near 500, it's the motor, wiring, config or something rubbing, not the code.");
            telemetry.update();
        }
        outtake.setPower(0);
    }
}
