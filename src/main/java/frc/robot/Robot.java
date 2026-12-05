package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.*;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.*;
import frc.robot.sim.BallSim;
import frc.robot.subsystems.*;

import java.util.Set;

public class Robot extends TimedRobot {

    private Swerve swerveSystem;
    private IntakeArmSystem intakeArmSystem;
    private IntakeCollectorSystem intakeCollectorSystem;
    private StorageSystem storageSystem;
    private TurretSubsystem turretSubsystem;
    private PitcherSystem pitcherSystem;
    private ShooterSystem shooterSystem;
    private FeederSubsystem feederSubsystem;
    private ShootingInterpolation interpolation;

    private Limelight limelight;
    private GameField gameField;
    private Pathplanner pathplanner;

    private CommandXboxController driverController;
    private CommandXboxController operationController;
    private SwerveDriveCommand swerveDriveCommand;

    private GroupCommands groupCommands;
    private SendableChooser<Command> autoChooser;

    private IntakeCollectCommand intakeCollectCommand;
    private IntakeDownCarefullyCommand intakeDownCarefullyCommand;
    private IntakeTargetPositionUpCommand intakeTargetPositionUpCommand;
    private IntakeCollectorUnjamCommand intakeCollectorUnjamCommand;
    private StopAllCommand stopAllCommand;

    private boolean isUP = true;

    private Encoder encoder;

    private BallSim ballSim;

    private double pitch, speed;

    @Override
    public void robotInit() {
        swerveSystem = new Swerve();
        intakeArmSystem = new IntakeArmSystem();
        intakeCollectorSystem = new IntakeCollectorSystem();
        storageSystem = new StorageSystem();
        turretSubsystem = new TurretSubsystem();
        pitcherSystem = new PitcherSystem();
        shooterSystem = new ShooterSystem();
        feederSubsystem = new FeederSubsystem();
        interpolation = new ShootingInterpolation();

        limelight = new Limelight("limelight-forward");
        gameField = new GameField(swerveSystem);
        pathplanner = new Pathplanner(swerveSystem);

        ballSim = RobotBase.isSimulation() ? new BallSim(swerveSystem, gameField) : null;

        intakeCollectCommand = new IntakeCollectCommand(intakeCollectorSystem);
        intakeDownCarefullyCommand = new IntakeDownCarefullyCommand(intakeArmSystem);
        intakeTargetPositionUpCommand = new IntakeTargetPositionUpCommand(intakeArmSystem);
        intakeCollectorUnjamCommand = new IntakeCollectorUnjamCommand(intakeCollectorSystem);
        stopAllCommand = new StopAllCommand(
                shooterSystem,
                pitcherSystem,
                turretSubsystem,
                intakeCollectorSystem,
                intakeArmSystem,
                feederSubsystem,
                storageSystem
        );

        encoder = new Encoder(1, 2);
        encoder.setDistancePerPulse(1 / 2048.0);

        driverController = new CommandXboxController(0);
        operationController = new CommandXboxController(1);

        driverController.rightBumper().toggleOnTrue(shootToHub());
        driverController.leftTrigger().toggleOnTrue(intakeCollectCommand);
        driverController.a().onTrue(intakeCollectorUnjamCommand);
        driverController.y().onTrue(
                Commands.either(
                        intakeDownCarefullyCommand.andThen(() -> isUP = false),
                        intakeTargetPositionUpCommand.andThen(() -> isUP = true),
                        () -> isUP
                )
        );
        driverController.start().onTrue(stopAllCommand);

        swerveDriveCommand = new SwerveDriveCommand(swerveSystem, driverController, true);
        groupCommands = new GroupCommands(
                swerveSystem,
                intakeArmSystem,
                intakeCollectorSystem,
                storageSystem,
                gameField,
                shooterSystem,
                pitcherSystem,
                turretSubsystem
        );

        swerveSystem.setDefaultCommand(swerveDriveCommand);
        turretSubsystem.setDefaultCommand(new TurretTrackHubCommand(turretSubsystem, gameField));

        SmartDashboard.putNumber("mmmm", interpolation.getFiringSolution(3.02).speedRpm);

        CommandScheduler.getInstance().onCommandInitialize((command) ->
                System.out.printf("CMD INIT %s %s\n", command.getName(), command.getClass().getName()));
        CommandScheduler.getInstance().onCommandInterrupt((command, opt) ->
                System.out.printf("CMD INT %s %s with %s\n", command.getName(), command.getClass().getName(), opt.toString()));
        CommandScheduler.getInstance().onCommandFinish((command) ->
                System.out.printf("CMD FIN %s %s\n", command.getName(), command.getClass().getName()));

        SmartDashboard.setDefaultNumber("TESTSetPitcherAngle", 0.0);
        SmartDashboard.setDefaultNumber("TESTSetShootSpeed", 0.0);
        SmartDashboard.putNumber("Shooter Target RPM", 0.0);
        SmartDashboard.putString("Shooter Setpoint Result", "Idle");

        autoChooser = new SendableChooser<>();
        autoChooser.setDefaultOption("None", Commands.none());
        autoChooser.addOption("ShootHubOnly", shootToHub());
        SmartDashboard.putData("Auto", autoChooser);
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();

        limelight.getPose().ifPresent(swerveSystem::addVisionMeasurement);

        double distance = gameField.getDistanceToHub(swerveSystem.getPose());
        //double turretToHub = gameField.calculateTurretAngleToHubDegrees();

        SmartDashboard.putNumber("DistanceToHub", distance);
        SmartDashboard.putNumber("TESTPitcherAngle", pitcherSystem.getPositionDegrees());
        SmartDashboard.putNumber("TESTShootSpeed", shooterSystem.getVelocityRPM());
        //SmartDashboard.putNumber("TESTTurretWantedAngle", turretToHub);
        SmartDashboard.putNumber("TESTTurretAngle", turretSubsystem.getPositionDegrees());

        /*Pose2d pose = swerveSystem.getPose();
        swerveSystem.getField().getObject("TurretToHub")
                .setPose(new Pose2d(pose.getTranslation(), Rotation2d.fromDegrees(turretToHub)));*/
    }

    @Override
    public void simulationInit() {
    }

    @Override
    public void simulationPeriodic() {
        if (ballSim != null) {
            ballSim.update();
        }
    }

    @Override
    public void disabledInit() {
    }

    @Override
    public void disabledPeriodic() {
    }

    @Override
    public void disabledExit() {
    }

    @Override
    public void teleopInit() {
        swerveDriveCommand.setAllianceSwapper();
    }

    @Override
    public void teleopPeriodic() {
    }

    @Override
    public void teleopExit() {
    }

    @Override
    public void autonomousInit() {
        Command auto = autoChooser.getSelected();
        if (auto != null) {
            CommandScheduler.getInstance().schedule(auto);
        }
    }

    @Override
    public void autonomousPeriodic() {
    }

    @Override
    public void autonomousExit() {
    }

    @Override
    public void testInit() {
        SmartDashboard.putNumber("TESTSetShootSpeed", 0);
        SmartDashboard.putNumber("TESTDistance", 0);
    }

    @Override
    public void testPeriodic() {
        double pitch = SmartDashboard.getNumber("TESTSetPitcherAngle", 0);
        double speed = SmartDashboard.getNumber("TESTSetShootSpeed", 0);

        feederSubsystem.set(0.5);

        if (this.pitch != pitch) {
            this.pitch = pitch;
            pitcherSystem.setPositionToPitch(pitch);
        }

        if (this.speed != speed) {
            this.speed = speed;
            shooterSystem.setRotateAtVelocity(speed);
        }
    }

    @Override
    public void testExit() {
        feederSubsystem.set(0);
        shooterSystem.setRotateAtVelocity(0);
    }

    public void launchBall() {
        if (ballSim == null) return;
        Pose3d robotPose = new Pose3d(swerveSystem.getPose());
        Pose3d shootPose = robotPose.plus(RobotMap.TURRET_POSE_ON_ROBOT);
        double firingAngleDegrees = pitcherSystem.translateSystemAngleToFiringAngle(pitcherSystem.getPositionDegrees());
        double firingDirectionDegrees = turretSubsystem.getPositionDegrees();
        double firingVelocityRpm = shooterSystem.getVelocityRPM();

        ballSim.launchBall(shootPose.getTranslation(), firingDirectionDegrees, firingVelocityRpm, firingAngleDegrees);
    }

    private Command shootToHub() {
        return Commands.defer(() -> {
            System.out.println("SHOOT COMMAND STARTED");
            double distance = gameField.getDistanceToHub(swerveSystem.getPose());
            return shootTo(distance);
        }, Set.of(pitcherSystem, shooterSystem, feederSubsystem, storageSystem));
    }

    private Command shootToAlliance() {
        return Commands.defer(() -> {
            System.out.println("SHOOT COMMAND STARTED");
            double distance = gameField.getDistanceToAlliance(swerveSystem.getPose());
            return shootTo(distance);
        }, Set.of(pitcherSystem, shooterSystem, feederSubsystem, storageSystem));
    }

    public Command shootTo(double distance) {
        System.out.println("DISTANCE: " + distance);
        SmartDashboard.putNumber("DISTANCE", distance);

        ShootingInterpolation.FiringSolution solution = interpolation.getFiringSolution(distance);

        System.out.println("ANGLE: " + solution.angleDegrees);
        SmartDashboard.putNumber("SPEED", solution.speedRpm);

        return new ParallelCommandGroup(
                new ParallelCommandGroup(
                        new MovePitcherToPosition(pitcherSystem, solution.angleDegrees),
                        new ShootAtRequiredSpeed(shooterSystem, solution.speedRpm)
                ),

                new SequentialCommandGroup(
                        Commands.waitSeconds(2),
                        new ParallelCommandGroup(
                            new FeedToShooterCommand(feederSubsystem),
                            new StorageFeedToShooterCommand(storageSystem),
                            Commands.repeatingSequence(
                                    new IntakeTargetPositionUpCommand(intakeArmSystem),
                                    Commands.waitSeconds(0.5),
                                    new IntakeDownCarefullyCommand(intakeArmSystem),
                                    Commands.waitSeconds(0.5)
                            )
                        )
                )
        );
    }
}