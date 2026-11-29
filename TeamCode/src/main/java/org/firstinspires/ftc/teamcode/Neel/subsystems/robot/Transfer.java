package org.firstinspires.ftc.teamcode.Neel.subsystems.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret.Shooter;

public class Transfer {
    public static double FEED_VELOCITY = -5600;
    public static double BACK_VELOCITY = 560;
    public static double PAUSE_BELOW = 0.90;
    public static double STUCK_READY_AT = 0.92;
    public static double DROP_FROM_PEAK = 0.04;
    public static double MIN_PAUSE_MS = 150;
    public static double AIM_GRACE_MS = 300;
    public static double BACK_OFF_VELOCITY = 1500;
    public static double BACK_OFF_MS = 150;
    public static double STALL_MS = 300;
    public static double STALL_RISE = 0.01;
    public static double STALL_BELOW = 0.9;

    private final DcMotorEx transfer;
    private final ElapsedTime pauseTimer = new ElapsedTime();
    private final ElapsedTime sinceAimed = new ElapsedTime();
    private boolean aimedOnce = false;
    private boolean feeding = false;
    private boolean paused = false;
    private String status = "waiting";
    private double peakVelocity = 0;
    private double lastShotVelocity = -1;
    private int lastShotGoal = 0;
    private int shots = 0;
    private double shotSpeed = 0;
    private final ElapsedTime backOffTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private boolean triggerWas = false;
    private double stallReference = 0;
    private int backOffs = 0;

    public Transfer(HardwareMap hardwareMap) {
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setPower(0);
    }

    public void runTriggerFeed(Shooter shooter, boolean triggerHeld, boolean aimReady) {
        int goal = shooter.getGoal();
        double velocity = shooter.getVelocity();
        if (aimReady) {
            aimedOnce = true;
            sinceAimed.reset();
        }
        boolean aimedRecently = aimedOnce && sinceAimed.milliseconds() <= AIM_GRACE_MS;
        if (triggerHeld && !triggerWas) {
            startBackOff(velocity);
        }
        triggerWas = triggerHeld;
        if (!triggerHeld || goal <= 0) {
            feeding = false;
            paused = false;
            peakVelocity = 0;
            shotSpeed = 0;
            status = "waiting";
        } else if (!feeding) {
            boolean ready = speedReady(shooter);
            if (ready && aimedRecently) {
                feeding = true;
                paused = false;
                peakVelocity = Math.min(goal, velocity);
                shotSpeed = 0;
            }
            status = !ready ? speedText(shooter) : aimedRecently ? "FEEDING" : "waiting for the turret to aim";
        } else if (paused) {
            if (speedReady(shooter) && pauseTimer.milliseconds() >= MIN_PAUSE_MS) {
                paused = false;
                peakVelocity = Math.min(goal, velocity);
            }
            status = paused ? "ball shot, " + speedText(shooter) : "FEEDING";
        } else {
            shotSpeed = Math.max(shotSpeed, velocity);
            peakVelocity = Math.min(goal, Math.max(peakVelocity, velocity));
            if (velocity < peakVelocity * (1 - DROP_FROM_PEAK) || velocity < goal * PAUSE_BELOW) {
                lastShotVelocity = shotSpeed;
                lastShotGoal = goal;
                shots++;
                paused = true;
                shotSpeed = 0;
                pauseTimer.reset();
                status = "ball shot, " + speedText(shooter);
            } else {
                status = "FEEDING";
            }
        }
        boolean waitingForSpeed = triggerHeld && goal > 0 && (!feeding || paused) && velocity < goal * STALL_BELOW;
        if (waitingForSpeed) {
            if (velocity > stallReference * (1 + STALL_RISE)) {
                stallReference = velocity;
                stallTimer.reset();
            } else if (stallTimer.milliseconds() >= STALL_MS) {
                startBackOff(velocity);
                backOffs++;
            }
        }
        boolean backingOff = triggerHeld && (!feeding || paused) && backOffTimer.milliseconds() < BACK_OFF_MS;
        if (feeding && !paused) {
            transfer.setVelocity(FEED_VELOCITY);
        } else if (backingOff) {
            transfer.setVelocity(BACK_OFF_VELOCITY);
            status = status + " (pulling the ball off the flywheel)";
        } else {
            transfer.setVelocity(0);
        }
    }

    private void startBackOff(double velocity) {
        backOffTimer.reset();
        stallTimer.reset();
        stallReference = velocity;
    }

    public int getBackOffs() {
        return backOffs;
    }

    private boolean speedReady(Shooter shooter) {
        double velocity = shooter.getVelocity();
        int goal = shooter.getGoal();
        boolean maxedButClose = shooter.isMaxedOut() && velocity >= goal * STUCK_READY_AT;
        return goal > 0 && (shooter.atSpeed() || maxedButClose);
    }

    private String speedText(Shooter shooter) {
        return String.format("waiting for flywheel speed (%.0f of %d)%s", shooter.getVelocity(), shooter.getGoal(),
                shooter.isMaxedOut() ? " - MAXED OUT, charge the battery or lower that speed" : "");
    }

    public void startFeeding() {
        feeding = false;
        peakVelocity = 0;
        pauseTimer.reset();
    }

    public void runFeeder(Shooter shooter, boolean allowed) {
        double velocity = shooter.getVelocity();
        int goal = shooter.getGoal();
        if (!allowed || goal <= 0) {
            feeding = false;
            peakVelocity = 0;
        } else if (feeding) {
            peakVelocity = Math.min(goal, Math.max(peakVelocity, velocity));
            if (velocity < peakVelocity * (1 - DROP_FROM_PEAK)) {
                feeding = false;
                pauseTimer.reset();
            }
        } else {
            if (speedReady(shooter) && pauseTimer.milliseconds() >= MIN_PAUSE_MS) {
                feeding = true;
                peakVelocity = Math.min(goal, velocity);
            }
        }
        transfer.setVelocity(feeding ? FEED_VELOCITY : 0);
    }

    public void forceFeed() {
        feeding = true;
        paused = false;
        status = "FORCE FEEDING";
        transfer.setVelocity(FEED_VELOCITY);
    }

    public void runBackward() {
        feeding = false;
        paused = false;
        transfer.setVelocity(BACK_VELOCITY);
    }

    public String lastShotText() {
        if (lastShotVelocity < 0 || lastShotGoal <= 0) {
            return "no ball shot yet";
        }
        return String.format("#%d left at %.0f (goal %d, %.0f%%)", shots, lastShotVelocity, lastShotGoal, 100 * lastShotVelocity / lastShotGoal);
    }

    public String getStatus() {
        return status;
    }

    public boolean isFeeding() {
        return feeding;
    }

    public void stop() {
        feeding = false;
        paused = false;
        status = "stopped";
        transfer.setVelocity(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("transfer", "%s | velocity %.0f", status, transfer.getVelocity());
    }
}
