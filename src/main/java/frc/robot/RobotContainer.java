package frc.robot;

import frc.robot.Constants.Controle;

import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;

import java.io.File;

import com.pathplanner.lib.auto.AutoBuilder;

import frc.robot.subsystems.SwerveSubsystem;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.networktables.GenericEntry;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
  private SwerveSubsystem swerve = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve"));
  private final SendableChooser<Command> autoChooser;

  private final CommandXboxController controleXbox = new CommandXboxController(Controle.xboxControle);

  public GenericEntry matchTimeEntry;
 
  public RobotContainer() {
    swerve.setDefaultCommand(swerve.driveCommandAlinharComJoystick(
      () -> MathUtil.applyDeadband(controleXbox.getLeftY(), Constants.Controle.DEADBAND),
      () -> MathUtil.applyDeadband(controleXbox.getLeftX(), Constants.Controle.DEADBAND),
      () -> controleXbox.getRightX(),
      () -> controleXbox.getRightY(),
      () -> controleXbox.rightBumper().getAsBoolean(),
      () -> controleXbox.leftBumper().getAsBoolean()));

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);

    configureBindings();
  }
  
  private void configureBindings() {
    if(!Robot.isReal()){
      controleXbox.start().onTrue(Commands.runOnce(() -> swerve.resetOdometry(new Pose2d(3, 3, new Rotation2d()))));
    }

    controleXbox.back().onTrue(Commands.runOnce(() -> swerve.zeroHeading()));

    controleXbox.a().whileTrue(swerve.driveAlign0(
    () -> MathUtil.applyDeadband(-controleXbox.getLeftY(), Constants.Controle.DEADBAND),
    () -> MathUtil.applyDeadband(-controleXbox.getLeftX(), Constants.Controle.DEADBAND)));

    new Trigger(() -> controleXbox.getLeftTriggerAxis() > 0.5).whileTrue(swerve.driveAlignToHub(
    () -> MathUtil.applyDeadband(controleXbox.getLeftY(), Constants.Controle.DEADBAND),
    () -> MathUtil.applyDeadband(controleXbox.getLeftX(), Constants.Controle.DEADBAND)));
  }

  public void init() {
    ShuffleboardTab tab = Shuffleboard.getTab("Match");

    matchTimeEntry = tab
        .add("Match Time", 0.0)
        .withWidget(BuiltInWidgets.kTextView)
        .getEntry();
  }

  public void periodic() {
    matchTimeEntry.setDouble(DriverStation.getMatchTime());
  }

  public void autoInit() {
    
  }

  public void teleOpinit() {
    swerve.holdCurrentHeading();
  }

  public void teleOP() {}

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
