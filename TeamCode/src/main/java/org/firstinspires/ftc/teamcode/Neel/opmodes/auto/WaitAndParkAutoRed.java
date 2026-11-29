package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;


@Autonomous(name = "Wait and Park Red", group = "Glitch")
public class WaitAndParkAutoRed extends WaitAndParkAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
