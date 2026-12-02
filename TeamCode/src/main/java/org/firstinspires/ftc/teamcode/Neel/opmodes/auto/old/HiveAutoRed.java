package org.firstinspires.ftc.teamcode.Neel.opmodes.auto.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;

@Autonomous(name = "Hive Auto Red", group = "Glitch", preselectTeleOp = "DefaultDrive Red")
public class HiveAutoRed extends HiveAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
