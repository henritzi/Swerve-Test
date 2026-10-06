package frc.robot;

import frc.robot.Constants.Controle;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import frc.robot.subsystems.SwerveSubsystem;

import java.io.File;

import com.pathplanner.lib.auto.AutoBuilder;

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
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
  private SwerveSubsystem swerve = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve"));
  private final SendableChooser<Command> autoChooser;

  private final XboxController pilotoSub = new XboxController(1);

  private CommandXboxController controleXbox = new CommandXboxController(Controle.xboxControle);

  public GenericEntry matchTimeEntry;
 
  public RobotContainer() {
    swerve.setDefaultCommand(swerve.driveCommandAlinharComJoystick(
      () -> MathUtil.applyDeadband(controleXbox.getLeftY(), Constants.Controle.DEADBAND),
      () -> MathUtil.applyDeadband(controleXbox.getLeftX(), Constants.Controle.DEADBAND),
      () -> MathUtil.applyDeadband(controleXbox.getRightX(), Constants.Controle.DEADBAND),
      () -> MathUtil.applyDeadband(controleXbox.getRightY(), Constants.Controle.DEADBAND),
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
  }

  public void init() {
    ShuffleboardTab tab = Shuffleboard.getTab("Match");

    matchTimeEntry = tab
        .add("Match Time", 0.0)
        .withWidget(BuiltInWidgets.kTextView)
        .getEntry();
  }

  public void periodic() {
    double time = DriverStation.getMatchTime();
    
    if (time < 0) {
        matchTimeEntry.setDouble(0.0);
    } else {
        matchTimeEntry.setDouble(time);
    }
  }

  public void autoInit() {
    
  }

  public void teleOpinit() {
    
  }

  public void teleOP() {}

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

}