package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotMap;
import frc.robot.subsystems.PitcherSystem;
import frc.robot.subsystems.TurretSubsystem;

public class ResetPitcherToPositionCommand extends Command {
    private final PitcherSystem system;

    public ResetPitcherToPositionCommand(PitcherSystem system){
        this.system = system;
        addRequirements(system);
    }

    @Override
    public void initialize() {
     //   system.set(-0.2);
    }

    @Override
    public void execute() {

    }

    @Override
    public void end(boolean interrupted) {
        system.stop();

        if (!interrupted) {
            double angle;
            if (system.isUp()) {
              angle = RobotMap.PITCHER_MAX_ANGLE_DEGREES;
            } else if (system.isDown()) {
                angle = 0;
            } else {
                angle = 0;
            }

            //system.setPosition(angle);
        }
    }

    @Override
    public boolean isFinished() {
        if (system.isDown() || system.isUp()) {
            return true;
        }

        return false;
    }
}
