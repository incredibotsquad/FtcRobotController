package org.firstinspires.ftc.teamcode.opmodes.teleop;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode; // Changed this
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Incredibot;
import org.firstinspires.ftc.teamcode.commands.LaunchReadinessCommand;
import org.firstinspires.ftc.teamcode.commands.LaunchRelocalizeCommand;
import org.firstinspires.ftc.teamcode.common.CrossOpModeStorage;
import org.firstinspires.ftc.teamcode.common.DriverBanner;

@TeleOp(name = "IncredibotsMecanumDrive", group = "TeleOp")
public class IncredibotsMecanumDrive extends LinearOpMode { // Changed this
    private Incredibot incredibot;
    private GamepadEx driverGamepad;
    private GamepadEx operatorGamepad;

    @Override
    public void runOpMode() throws InterruptedException {
        // 1. INITIALIZATION PHASE (Everything before the while loop)
        driverGamepad = new GamepadEx(gamepad1);
        operatorGamepad = new GamepadEx(gamepad2);

        incredibot = new Incredibot(
                hardwareMap,
                PanelsTelemetry.INSTANCE.getTelemetry());




        Log.i("IncredibotsMecanumDrive. Crossopmode pose: ", CrossOpModeStorage.currentPose.toString());

        //use cross opmode storage to ensure odometry knows where we started from.
        //odometry subsystem periodically updates this in cross oomode storage.
        incredibot.odometrySubsystem.resetPose(CrossOpModeStorage.currentPose.getX(), CrossOpModeStorage.currentPose.getY(), Math.toDegrees(CrossOpModeStorage.currentPose.getHeading()));

        // Limelight relocalization no longer runs here: it runs during launches and on the operator's
        // right stick button (LaunchRelocalizeCommand / RelocalizeWithLimelightCommand).

        // 2. THE INIT-LOOP (Runs after you hit INIT, but before you hit START)
        while (opModeInInit()) {
            // Manually run the scheduler so the RelocalizeCommand can sample tags
            CommandScheduler.getInstance().run();

//            telemetry.addData("Status", "READY - Relocalizing...");
//            telemetry.addData("Current Pose", incredibot.odometrySubsystem.getPose().toString());

            // Update your custom telemetry panels
            DriverBanner.render(telemetry); // big RELOCALIZED banner for a few seconds
            PanelsTelemetry.INSTANCE.getTelemetry().update(telemetry);
        }

        // 3. START PHASE (Runs once when you hit the START button)
        waitForStart();

        // Restore the turret only after START: commanding the servo during INIT can move it
        // (G304.H / G403), e.g. if it hadn't reached its last commanded position when AUTO ended.
        if (!Incredibot.DRIVE_ONLY_MODE) {
            incredibot.launchSubsystem.setTurretPosition(CrossOpModeStorage.turretPosition);
        }

        //this is done later to avoid all the other commands from running.
        incredibot.initialize(Incredibot.OpModeType.TELEOP, driverGamepad, operatorGamepad);

        // Raise the intake bar at START (an auto stopped mid-intake can leave it lowered). Not in INIT: commanding a
        // servo that moves it is not allowed then (G304.H / G403).
        incredibot.intakeBarSubsystem.raise();

        // 4. MAIN TELEOP LOOP
        while (opModeIsActive() && !isStopRequested()) {
            // The scheduler runs all active commands (including Relocalize and Drive)
            CommandScheduler.getInstance().run();

            // Always on the Driver Hub: Limelight relocalization state (launch auto + right stick button).
            PanelsTelemetry.INSTANCE.getTelemetry().addData("LL relocalize", LaunchRelocalizeCommand.status());
            PanelsTelemetry.INSTANCE.getTelemetry().addData("Feed mode (op dpad R)", org.firstinspires.ftc.teamcode.common.LaunchFeedMode.status());
            // Always on the Driver Hub (not gated by DebugTelemetry): operator X toggles it.
            PanelsTelemetry.INSTANCE.getTelemetry().addData("Moving shots (op X)",
                    LaunchReadinessCommand.ENABLE_MOVING_SHOT_COMPENSATION ? "ON" : "off");
            // Operator RPM trim (op dpad up / down / left), only when LaunchReadinessCommand.RPM_TRIM_ENABLED is on.
            if (LaunchReadinessCommand.RPM_TRIM_ENABLED) {
                PanelsTelemetry.INSTANCE.getTelemetry().addData("RPM trim", LaunchReadinessCommand.rpmTrimStatus());
            }

            // Update your custom telemetry panels
            DriverBanner.render(telemetry); // big RELOCALIZED banner for a few seconds
            PanelsTelemetry.INSTANCE.getTelemetry().update(telemetry);
        }

        // 5. CLEANUP
        CommandScheduler.getInstance().reset();
    }
}
