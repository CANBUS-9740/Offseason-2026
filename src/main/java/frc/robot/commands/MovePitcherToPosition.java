package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.PitcherSystem;

public class MovePitcherToPosition extends Command {

    private final PitcherSystem pitcherSystem;
    private final double targetAngleDegrees;

    public MovePitcherToPosition(PitcherSystem pitcherSystem, double targetAngleDegrees) {
        this.pitcherSystem = pitcherSystem;
        this.targetAngleDegrees = targetAngleDegrees;
        addRequirements(pitcherSystem);
    }

    @Override
    public void initialize() {
        SmartDashboard.putBoolean("bitch", false);
        pitcherSystem.setPositionToPitch(targetAngleDegrees);
    }

    @Override
    public void execute() {
    }

    @Override
    public void end(boolean interrupted) {
        SmartDashboard.putBoolean("bitch", true);
        pitcherSystem.stop();
    }

    @Override
    public boolean isFinished() {
        return pitcherSystem.isAtPosition(targetAngleDegrees);
    }
}
