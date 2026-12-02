package org.firstinspires.ftc.teamcode.Neel.opmodes.auto.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;

@Autonomous(name = "Hive Auto Blue", group = "Glitch", preselectTeleOp = "DefaultDrive Blue")
public class HiveAutoBlue extends HiveAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
