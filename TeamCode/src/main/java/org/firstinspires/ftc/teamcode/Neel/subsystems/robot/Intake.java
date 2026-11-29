package org.firstinspires.ftc.teamcode.Neel.subsystems.robot;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    public static double IN_POWER = -0.7;
    public static double OUT_POWER = 0.7;
    public static String FLOWER_NAME = "flowerIntake";
    public static double FLOWER_UP_POS = 0;
    public static double FLOWER_DOWN_POS = 0.68;

    private final DcMotorEx intake;
    private Servo flower;

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        try {
            flower = hardwareMap.get(Servo.class, FLOWER_NAME);
        } catch (Exception e) {
            flower = null;
        }
        stop();
    }

    public void setIntake(double power) {
        intake.setPower(power);
    }

    public void setFlower(double position) {
        if (flower != null) {
            flower.setPosition(position);
        }
    }


    public void flowerUp() {
        setFlower(FLOWER_UP_POS);
    }

    public void flowerDown() {
        setFlower(FLOWER_DOWN_POS);
    }

    public boolean hasFlower() {
        return flower != null;
    }

    public void stop() {
        setIntake(0);
    }
    public void start() {
        setIntake(Intake.IN_POWER);
    }
    public void reverse() {
        setIntake(Intake.OUT_POWER);
    }
}
