package frc.robot;

import com.revrobotics.REVLibError;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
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

import java.util.Optional;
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

    private Command collectCommand;
    private Command stopCollectCommand;
    private boolean isCollecting = false;
    private Command waitUntilNoMoreBallsToShooterCommand;


    private MovePitcherToPosition movePitcherToPosition;
    private IntakeCollectCommand intakeCollectCommand;
    private ShootAtRequiredSpeed shootAtRequiredSpeed;
    private IntakeDownCarefullyCommand intakeDownCarefullyCommand;
    private IntakeTargetPositionUpCommand intakeTargetPositionUpCommand;
    private TurretTrackHubCommand turretTrackHubCommand;
    private StorageFeedToShooterCommand storageFeedToShooterCommand;

    Encoder encoder;

    private BallSim ballSim;

    double pitch, speed;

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

        intakeCollectCommand = new IntakeCollectCommand(intakeCollectorSystem);
        intakeDownCarefullyCommand = new IntakeDownCarefullyCommand(intakeArmSystem);
        intakeTargetPositionUpCommand = new IntakeTargetPositionUpCommand(intakeArmSystem);
        turretTrackHubCommand = new TurretTrackHubCommand(turretSubsystem,gameField);
        storageFeedToShooterCommand = new StorageFeedToShooterCommand(storageSystem);

        encoder = new Encoder(1, 2);
        encoder.setDistancePerPulse(1 / 2048.0);

        if (RobotBase.isSimulation()) {
            ballSim = new BallSim(swerveSystem, gameField);
        } else {
            ballSim = null;
        }

        limelight = new Limelight("limelight-forward");

        gameField = new GameField(swerveSystem);
        pathplanner = new Pathplanner(swerveSystem);

        driverController = new CommandXboxController(0);
        operationController = new CommandXboxController(1);
        //driverController.x().onTrue(new InstantCommand(this::launchBall));
        driverController.rightBumper().toggleOnTrue(shootToHub());
        driverController.leftTrigger().toggleOnTrue(intakeCollectCommand);
        driverController.x().onTrue(intakeTargetPositionUpCommand);
        driverController.b().onTrue(intakeDownCarefullyCommand);
        driverController.y().onTrue(storageFeedToShooterCommand);

        swerveDriveCommand = new SwerveDriveCommand(swerveSystem, driverController, true);
        groupCommands = new GroupCommands(swerveSystem, intakeArmSystem, intakeCollectorSystem, storageSystem, gameField, shooterSystem, pitcherSystem, turretSubsystem);

        swerveSystem.setDefaultCommand(swerveDriveCommand);
        turretSubsystem.setDefaultCommand(new TurretTrackHubCommand(turretSubsystem, gameField));

        SmartDashboard.putNumber("mmmm",interpolation.getFiringSolution(3.02).speedRpm);

        CommandScheduler.getInstance().onCommandInitialize((command) -> {
            System.out.printf("CMD INIT %s %s\n", command.getName(), command.getClass().getName());
        });
        CommandScheduler.getInstance().onCommandInterrupt((command, opt) -> {
            System.out.printf("CMD INT %s %s with %s\n", command.getName(), command.getClass().getName(), opt.toString());
        });
        CommandScheduler.getInstance().onCommandFinish((command) -> {
            System.out.printf("CMD FIN %s %s\n", command.getName(), command.getClass().getName());
        });

        SmartDashboard.setDefaultNumber("TESTSetPitcherAngle", 0.0);
        SmartDashboard.setDefaultNumber("TESTSetShootSpeed", 0.0);
        SmartDashboard.putNumber("Shooter Target RPM", 0.0);
        SmartDashboard.putString("Shooter Setpoint Result", "Idle");

        autoChooser = new SendableChooser<>();
    }

    @Override
    public void robotPeriodic() {
        SmartDashboard.updateValues();
        CommandScheduler.getInstance().run();

        double distance = gameField.getDistanceToHub(swerveSystem.getPose());
        SmartDashboard.putNumber("DistanceToHub", distance);
        SmartDashboard.putNumber("TESTPitcherAngle", pitcherSystem.getPositionDegrees());
        SmartDashboard.putNumber("TESTShootSpeed", shooterSystem.getVelocityRPM());
        SmartDashboard.putNumber("TESTTurretWantedAngle", gameField.calculateTurretAngleToHubDegrees());
        SmartDashboard.putNumber("TESTTurretAngle", turretSubsystem.getPositionDegrees());
        SmartDashboard.putNumber("TESTShootRPMreal",shooterSystem.getVelocityRPM());

        Optional<LimelightHelpers.PoseEstimate> poseOpt = limelight.getPose();
        if (poseOpt.isPresent()) {
            LimelightHelpers.PoseEstimate posCam = poseOpt.get();
            swerveSystem.addVisionMeasurement(posCam);
        }
        double turretToHub = gameField.calculateTurretAngleToHubDegrees();
        Pose2d pose = swerveSystem.getPose();
        Pose2d turret = new Pose2d(pose.getTranslation(), Rotation2d.fromDegrees(turretToHub));
        swerveSystem.getField().getObject("TurretToHub").setPose(turret);

        SmartDashboard.putNumber("EncoderAB", encoder.get());
        SmartDashboard.putNumber("EncoderABRate", encoder.getRate() * 60);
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
        //storageSystem.moveGeneralRollers(0.5);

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
            double distance =
                    gameField.getDistanceToHub(swerveSystem.getPose());
            return shootTo(distance);
        }, Set.of(pitcherSystem, shooterSystem, feederSubsystem));
    }

    private Command shootToAlliance() {
        return Commands.defer(() -> {
            System.out.println("SHOOT COMMAND STARTED");
            double distance = gameField.getDistanceToAlliance(swerveSystem.getPose());
            return shootTo(distance);
        }, Set.of(pitcherSystem, shooterSystem, feederSubsystem));
    }

    public Command shootTo(double distance) {
        System.out.println("DISTANCE: " + distance);
        SmartDashboard.putNumber("DISTANCE",distance);

        ShootingInterpolation.FiringSolution solution =
                interpolation.getFiringSolution(distance);

        System.out.println("ANGLE: " + solution.angleDegrees);
        SmartDashboard.putNumber("SPEED" , solution.speedRpm);

        return new ParallelCommandGroup(
                new ParallelCommandGroup(
                        new MovePitcherToPosition(
                                pitcherSystem, solution.angleDegrees),
                        new ShootAtRequiredSpeed(
                                shooterSystem, solution.speedRpm)
                ),
                new SequentialCommandGroup(
                        Commands.waitSeconds(1),
                        new FeedToShooterCommand(feederSubsystem)
                )
        );
    }
}