package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

/**
 * Runs the intake and transfer in reverse to eject artifacts.
 * Bind with whileHeld(): it runs until the button is released, then stops the intake.
 * Requiring the intake interrupts the default intake command while held; the scheduler
 * restarts the default command on release.
 */
public class ReverseIntakeCommand extends CommandBase {
    private final IntakeSubsystem intake;
    private long startMs;
    private boolean countReset;

    public ReverseIntakeCommand(IntakeSubsystem intakeSubsystem) {
        this.intake = intakeSubsystem;
        addRequirements(intakeSubsystem);
    }

    @Override
    public void initialize() {
        startMs = System.nanoTime() / 1_000_000L;
        countReset = false;
        intake.reverseIntakeAndTransfer();
    }

    @Override
    public void execute() {
        // Re-apply every loop in case something else touched the motors
        intake.reverseIntakeAndTransfer();
        // Held IntakeSubsystem.BACK_HOLD_RESET_MS: everything is out, count back to 0.
        long held = System.nanoTime() / 1_000_000L - startMs;
        if (!countReset && IntakeSubsystem.BACK_HOLD_RESET_MS > 0 && held >= IntakeSubsystem.BACK_HOLD_RESET_MS) {
            countReset = true;
            intake.resetCountByOperator();
            org.firstinspires.ftc.teamcode.common.DriverBanner.show("BALL COUNT RESET", "BACK held " + IntakeSubsystem.BACK_HOLD_RESET_MS + " ms: count = 0", "#FFD740");
        }
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopIntakeAndTransfer();
    }

    @Override
    public boolean isFinished() {
        return false; // runs until the button is released (whileHeld cancels it)
    }
}
