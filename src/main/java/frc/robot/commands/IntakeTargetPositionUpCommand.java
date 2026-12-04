package frc.robot.commands;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotMap;
import frc.robot.subsystems.IntakeArmSystem;

public class IntakeTargetPositionUpCommand extends Command {
    private final IntakeArmSystem intakeArmSystem;


    public IntakeTargetPositionUpCommand(IntakeArmSystem intakeArmSystem) {
        this.intakeArmSystem = intakeArmSystem;


        addRequirements(intakeArmSystem);
    }

    @Override
    public void initialize() {
        intakeArmSystem.set(0.5);
    }

    @Override
    public void execute() {

    }

    @Override
    public boolean isFinished() {
        return intakeArmSystem.getPositionDegrees() >= 94;
    }

    @Override
    public void end(boolean interrupted) {
        intakeArmSystem.stop();
    }
}