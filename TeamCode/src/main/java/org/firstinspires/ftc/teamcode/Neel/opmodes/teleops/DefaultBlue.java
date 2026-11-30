package org.firstinspires.ftc.teamcode.Neel.opmodes.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;

@TeleOp(name = "DefaultDrive Blue", group = "Glitch")
public class DefaultBlue extends DefaultDrive {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

}
