package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.*;
import frc.robot.sim.BallSim;
import frc.robot.commands.*;
import frc.robot.subsystems.*;
import swervelib.SwerveModule;

import java.util.Optional;

public class Robot extends TimedRobot {

    private Swerve swerveSystem;
    private IntakeArmSystem intakeArmSystem;
    private IntakeCollectorSystem intakeCollectorSystem;
    private StorageSystem storageSystem;
    private TurretSubsystem turretSubsystem;
    private PitcherSystem pitcherSystem;
    private ShooterSystem shooterSystem;
    private FeederSubsystem feederSubsystem;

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
    private BallSim ballSim;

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
        movePitcherToPosition = new MovePitcherToPosition(pitcherSystem,20);

        if (RobotBase.isSimulation()) {
            ballSim = new BallSim(swerveSystem, gameField);
        } else {
            ballSim = null;
        }

        limelight = new Limelight("limelight-forward");

        gameField = new GameField(swerve.System);
        pathplanner = new Pathplanner(swerveSystem);

        driverController = new CommandXboxController(0);
        operationController = new CommandXboxController(1);
//        driverController.x().onTrue(new InstantCommand(this::launchBall));

        swerveDriveCommand = new SwerveDriveCommand(swerveSystem, driverController, false);
        groupCommands = new GroupCommands(swerveSystem, intakeArmSystem, intakeCollectorSystem, storageSystem, gameField, shooterSystem, pitcherSystem ,turretSubsystem);

        swerveSystem.setDefaultCommand(swerveDriveCommand);

        CommandScheduler.getInstance().onCommandInitialize((command)-> {
            System.out.printf("CMD INIT %s %s\n", command.getName(), command.getClass().getName());
        });
        CommandScheduler.getInstance().onCommandInterrupt((command, opt)-> {
            System.out.printf("CMD INT %s %s with %s\n", command.getName(), command.getClass().getName(), opt.toString());
        });
        CommandScheduler.getInstance().onCommandFinish((command)-> {
            System.out.printf("CMD FIN %s %s\n", command.getName(), command.getClass().getName());
        });

        autoChooser = new SendableChooser<>();

        /*operationController.y().onTrue(new InstantCommand(() -> {
            isCollecting = !isCollecting;

            if (isCollecting) {
                CommandScheduler.getInstance().schedule(collectCommand);
            } else {
                CommandScheduler.getInstance().schedule(stopCollectCommand);
            }
        }));*/


        // Final operation controller:

        /*collectCommand = groupCommands.intakeAndCollect();
        stopCollectCommand = groupCommands.stopIntakeAndStopCollect();

        operationController.x().onTrue(groupCommands.shootHub());
        operationController.rightBumper().onTrue(groupCommands.shootForBallTransfer());
        Ultrasonic.setAutomaticMode(true);

        operationController.a().whileTrue(groupCommands.intakeUnjam1());
        operationController.start().onTrue(groupCommands.cancelAllCommands());
        operationController.b().whileTrue(groupCommands.intakeUnjam2());
        operationController.leftBumper().onTrue(groupCommands.shootForBallTransfer());
        operationController.pov(270).onTrue(groupCommands.shoot(2));
        swerveSystem.setDefaultCommand(swerveDriveCommand);
        turretSubsystem.setDefaultCommand(new TurretTrackHubCommand(turretSubsystem, gameField));

        driverController.start().onTrue(groupCommands.cancelAllCommands());



        autoChooser.addOption("dontMove", null);
        autoChooser.addOption("middle:", groupCommands.autoMiddle());
        autoChooser.addOption("right:", groupCommands.autoSideRight());
        autoChooser.addOption("left:", groupCommands.autoSideLeft());
        SmartDashboard.putData("auto chooser", autoChooser);*/

        /*  operationController.a().onTrue(new MovePitcherToPosition(pitcherSystem, 10));
        operationController.y().onTrue(new MovePitcherToPosition(pitcherSystem, 20));
        operationController.x().onTrue(new MoveTurretToPositionCommand(turretSubsystem, 45));
        operationController.b().onTrue(new MoveTurretToPositionCommand(turretSubsystem, -45));
        operationController.rightBumper().onTrue(new ShootAtRequiredSpeed(shooterSystem, 2000));*/
    }

    @Override
    public void robotPeriodic() {
        SmartDashboard.updateValues();
        CommandScheduler.getInstance().run();

        Optional<LimelightHelpers.PoseEstimate> poseOpt = limelight.getPose();
        if (poseOpt.isPresent()) {
            LimelightHelpers.PoseEstimate posCam = poseOpt.get();
            swerveSystem.addVisionMeasurement(posCam);
        }
        double turretToHub = gameField.calculateTurretAngleToHubDegrees();
        Pose2d pose = swerveSystem.getPose();
        Pose2d turret = new Pose2d(pose.getTranslation(), Rotation2d.fromDegrees(turretToHub));
        swerveSystem.getField().getObject("TurretToHub").setPose(turret);
    }

    @Override
    public void simulationInit() {

    }

    @Override
    public void simulationPeriodic() {
        ballSim.update();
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

    double pitch, speed;

    @Override
    public void teleopInit() {
        //swerveSystem.drive(new ChassisSpeeds(0.5, 0, 0));
        //swerveSystem.swerveDrive.getModules()[0].setAngle(0);

        /*for (SwerveModule module : swerveSystem.swerveDrive.getModules()) {
            module.setAngle(90);
        }*/
        //CommandScheduler.getInstance().schedule(new ResetTurretToPositionCommand(turretSubsystem));
        //CommandScheduler.getInstance().schedule(new ResetPitcherToPositionCommand(pitcherSystem));
        //CommandScheduler.getInstance().schedule(new TurretTrackHubCommand(turretSubsystem, gameField));
        //CommandScheduler.getInstance().schedule(new MovePitcherToPosition(pitcherSystem,20));

        //CommandScheduler.getInstance().schedule(new ShootAtRequiredSpeed(shooterSystem, 2000));
        //CommandScheduler.getInstance().schedule(new FeedToShooterCommand(feederSubsystem));
        //CommandScheduler.getInstance().schedule((new MovePitcherToPosition(pitcherSystem,0)));



    }

    @Override
    public void teleopPeriodic() {
        SmartDashboard.putNumber("TESTPitcherAngle", pitcherSystem.getPositionDegrees());
        SmartDashboard.putNumber("TESTShootSpeed", shooterSystem.getVelocityRPM());

        double pitch = SmartDashboard.getNumber("TESTSetPitcherAngle", 0);
        double speed = SmartDashboard.getNumber("TESTSetShootSpeed", 0);

        if (this.pitch != pitch) {
            this.pitch = pitch;
            pitcherSystem.setPositionToPitch(pitch);
        }

        if (this.speed != speed) {
            this.speed = speed;
            shooterSystem.setRotateAtVelocity(speed);
        }

        double distance = gameField.getDistanceToHub(swerveSystem.getPose());
        double angle = pitcherSystem.calculateFiringAngleDegrees(distance, speed);
        SmartDashboard.putNumber("TESTDistanceToHub", distance);
        SmartDashboard.putNumber("TESTShootAngle", angle);
        SmartDashboard.putNumber("TESTPitcherAngle", pitcherSystem.translateFiringAngleToSystemAngle(angle));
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
//        SmartDashboard.putNumber("TESTSetShootSpeed", 0);
//        SmartDashboard.putNumber("TESTDistance", 0);
    }

    @Override
    public void testPeriodic() {
//        double distance = SmartDashboard.getNumber("TESTDistance", 0);
//        double speed = SmartDashboard.getNumber("TESTSetShootSpeed", 0);
//
//        double angle = pitcherSystem.calculateFiringAngleDegrees(distance, speed);
//        SmartDashboard.putNumber("TESTShootAngle", angle);
//        SmartDashboard.putNumber("TESTPitcherAngle", pitcherSystem.translateFiringAngleToSystemAngle(angle));
    }

    @Override
    public void testExit() {

    }

//    public void launchBall() {
//        Pose3d robotPose = new Pose3d(swerveSystem.getPose());
//        Pose3d shootPose = robotPose.plus(RobotMap.TURRET_POSE_ON_ROBOT);
//        double firingAngleDegrees = pitcherSystem.translateSystemAngleToFiringAngle(pitcherSystem.getPositionDegrees());
//        double firingDirectionDegrees = turretSubsystem.getPositionDegrees();
//        double firingVelocityRpm = shooterSystem.getVelocityRPM();
//
//        ballSim.launchBall(shootPose.getTranslation(), firingDirectionDegrees, firingVelocityRpm, firingAngleDegrees);
//    }
}