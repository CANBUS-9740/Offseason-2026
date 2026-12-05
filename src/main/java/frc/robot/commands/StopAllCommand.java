package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.*;

public class StopAllCommand extends Command {
    private final ShooterSystem shooterSystem;
    private final PitcherSystem pitcherSystem;
    private final TurretSubsystem turretSubsystem;
    private final IntakeCollectorSystem intakeCollectorSystem;
    private final IntakeArmSystem intakeArmSystem;
    private final FeederSubsystem feederSubsystem;
    private final StorageSystem storageSystem;

    public StopAllCommand(ShooterSystem shooterSystem, PitcherSystem pitcherSystem,
                          TurretSubsystem turretSubsystem, IntakeCollectorSystem intakeCollectorSystem,
                          IntakeArmSystem intakeArmSystem, FeederSubsystem feederSubsystem,
                          StorageSystem storageSystem) {
        this.shooterSystem = shooterSystem;
        this.pitcherSystem = pitcherSystem;
        this.turretSubsystem = turretSubsystem;
        this.intakeCollectorSystem = intakeCollectorSystem;
        this.intakeArmSystem = intakeArmSystem;
        this.feederSubsystem = feederSubsystem;
        this.storageSystem = storageSystem;

        // Interrupts any command currently running on these subsystems
        addRequirements(shooterSystem, pitcherSystem, turretSubsystem,
                intakeCollectorSystem, intakeArmSystem, feederSubsystem, storageSystem);
    }

    @Override
    public void initialize() {
        shooterSystem.stop();
        pitcherSystem.stop();
        turretSubsystem.stopMotor();
        intakeCollectorSystem.stop();
        intakeArmSystem.stop();
        feederSubsystem.stop();
        storageSystem.stopMotors();
    }

    @Override
    public boolean isFinished() {
        return true; // one-shot: stop everything, then end
    }
}