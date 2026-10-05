package frc.robot.subsystems;

import static edu.wpi.first.units.Units.DegreesPerSecond;

import java.io.File;

//import java.util.concurrent.Flow.Publisher;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
//import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
//import edu.wpi.first.units.measure.AngularVelocityUnit;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
//import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.Java_Is_AllMight.Sensors.LimelightHelpers;
import frc.robot.Constants;
import frc.robot.Constants.SwerveConfigs;
import swervelib.SwerveController;
import swervelib.SwerveDrive;
import swervelib.math.SwerveMath;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveDrive swerveDrive;
    
    private final StructPublisher<Pose2d> poseVisionPublisher = 
      NetworkTableInstance.getDefault()
        .getStructTopic("PoseVision", Pose2d.struct)
        .publish();

    private final StructPublisher<Pose2d> posePublisher = 
      NetworkTableInstance.getDefault()
        .getStructTopic("Pose", Pose2d.struct)
        .publish();

    private double speedMultiplier = 1.0;

    private BooleanSupplier rejectVision = () -> false;

    private static final Translation2d BLUE_HUB_CENTER = Constants.MapConstants.BLUE_HUB_CENTER;
    private static final Translation2d RED_HUB_CENTER = Constants.MapConstants.RED_HUB_CENTER;

    public SwerveSubsystem(File directory) {
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

        try {
        swerveDrive = new SwerveParser(directory).createSwerveDrive(Constants.Dimensoes.MAX_SPEED);
        } catch (Exception e) {
          throw new RuntimeException(e);
        }
        swerveDrive.setHeadingCorrection(Constants.SwerveConfigs.headingCorrection);
        swerveDrive.angularVelocityCorrection = SwerveConfigs.usarCorrecaoDesvioVelocidadeAngular;
        swerveDrive.angularVelocityCoefficient = SwerveConfigs.coeficienteCorecaoAngVel;
        swerveDrive.setMotorIdleMode(true);

        setupPathPlanner();
        //swerveDrive.stopOdometryThread();
    }
    
    @Override
    public void periodic() {
      swerveDrive.updateOdometry();
      posePublisher.set(getPose());
      SmartDashboard.putNumber("Pose/X", getPose().getX());
      SmartDashboard.putNumber("Pose/Y", getPose().getY());


     LimelightHelpers.SetRobotOrientation(
        "limelight",
        getHeading().getDegrees(),
        0,0,0,0,0
      );
      LimelightHelpers.PoseEstimate mt1 = 
        LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight");
   
      boolean doRejectUpdate = false;
  
      if(Math.abs(
        swerveDrive.getGyro()
          .getYawAngularVelocity()
          .in(DegreesPerSecond)
      ) > 180) {
        doRejectUpdate = true;
      }
   
      if(mt1 == null || mt1.tagCount == 0) {
        doRejectUpdate = true;
      }
      if(rejectVision.getAsBoolean()) {
        doRejectUpdate = true;
      }
      if(!doRejectUpdate) {
        swerveDrive.setVisionMeasurementStdDevs(
          VecBuilder.fill(.7,.7,9999999)
        );
        swerveDrive.addVisionMeasurement(
            mt1.pose,
            mt1.timestampSeconds
        );
        poseVisionPublisher.set(mt1.pose);
      }

}
    // Câmera montada na turret: visão é descartada enquanto a condição for verdadeira
    public void setVisionRejectCondition(BooleanSupplier condition) {
      rejectVision = condition;
    }

      public void setupPathPlanner() {
    RobotConfig config;
    try
    {
      config = RobotConfig.fromGUISettings();

      final boolean enableFeedforward = true;
      AutoBuilder.configure(
          this::getPose,
          this::resetOdometry,
          this::getRobotVelocity,
          (speedsRobotRelative, moduleFeedForwards) -> {
            if (enableFeedforward)
            {
              swerveDrive.drive(
                  speedsRobotRelative,
                  swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                  moduleFeedForwards.linearForces()
                               );
            } else
            {
              swerveDrive.setChassisSpeeds(speedsRobotRelative);
            }
          },
          new PPHolonomicDriveController(
          new PIDConstants(5,0,0),
          new PIDConstants(5,0,0)
          ),
          config,
          // The robot configuration
          () -> {
            // Boolean supplier that controls when the path will be mirrored for the red alliance
            // This will flip the path being followed to the red side of the field.
            // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent())
            {
              return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
          },
          this
          // Reference to this subsystem to set requirements
                           );

    } catch (Exception e)
    {
      // Handle exception as needed
      e.printStackTrace();
    }
  }

  //Movimenta o robô com o joystick esquerdo, e mira o robo no ângulo no qual o joystick está apontando
  public Command driveCommandAlinharComJoystick(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier headingX,
                              DoubleSupplier headingY, BooleanSupplier boostSupplier, BooleanSupplier lowSupplier)
  {
    return run(() -> {
      double xInput = translationX.getAsDouble(); 
      double yInput = translationY.getAsDouble();
      double xHeading = headingX.getAsDouble();
      double yHeading = headingY.getAsDouble();

      xInput = -xInput;
      yInput = -yInput; 
      xHeading = -headingX.getAsDouble();
      yHeading = -headingY.getAsDouble();

      // Na Red o piloto olha para -X do campo
      if (isRedAlliance()) {
        xInput = -xInput;
        yInput = -yInput;
        xHeading = -xHeading;
        yHeading = -yHeading;
      }

      Translation2d inputs = new Translation2d(xInput , yInput);
      if(boostSupplier.getAsBoolean()){
        inputs = SwerveMath.scaleTranslation(inputs, 1.4 * speedMultiplier);
      }else if(lowSupplier.getAsBoolean()){
        inputs = SwerveMath.scaleTranslation(inputs, 0.3 * speedMultiplier);
      }else{
        inputs = SwerveMath.scaleTranslation(inputs, 0.85 * speedMultiplier);
      }

      // Faz o robô se mover
      driveFieldOriented(swerveDrive.swerveController.getTargetSpeeds(inputs.getX(), inputs.getY(),
                                                                      xHeading,
                                                                      yHeading,
                                                                      getHeading().getRadians(),
                                                                      swerveDrive.getMaximumChassisVelocity()));
    });
  }

  //Movimenta o robô com o joystick esquerdo, e gira o robô na intensidade na qual o joystick direito está para o lado
  public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX)
  {
    return run(() -> {
      double xInput = Math.pow(translationX.getAsDouble(), 3); 
      double yInput = Math.pow(translationY.getAsDouble(), 3); 
      // Faz o robô se mover
      swerveDrive.drive(new Translation2d(xInput * swerveDrive.getMaximumChassisVelocity(),
                                          yInput * swerveDrive.getMaximumChassisVelocity()),
                        angularRotationX.getAsDouble() * swerveDrive.getMaximumChassisAngularVelocity(),
                        true,
                        false);
    });
  }

  public Command driveAlign180(DoubleSupplier translationX, DoubleSupplier translationY)
  {
    return run(() -> {
      double xInput = Math.pow(translationX.getAsDouble(), 3); 
      double yInput = Math.pow(translationY.getAsDouble(), 3); 
      double omega = swerveDrive.swerveController.headingCalculate(this.getHeading().getRadians(), Rotation2d.fromDegrees(180).getRadians());
      // Faz o robô se mover
      swerveDrive.drive(new Translation2d(
        xInput * swerveDrive.getMaximumChassisVelocity(),
        yInput * swerveDrive.getMaximumChassisVelocity()),
        omega,true,
        false);                 
    });
  }

  public Command driveAlign0(DoubleSupplier translationX, DoubleSupplier translationY)
  {
    return run(() -> {
      double xInput = Math.pow(translationX.getAsDouble(), 3);
      double yInput = Math.pow(translationY.getAsDouble(), 3);
      Rotation2d forward = Rotation2d.kZero;
      if (isRedAlliance()) {
        xInput = -xInput;
        yInput = -yInput;
        forward = Rotation2d.k180deg;
      }
      double omega = swerveDrive.swerveController.headingCalculate(this.getHeading().getRadians(), forward.getRadians());
      // Faz o robô se mover
      swerveDrive.drive(new Translation2d(
        xInput * swerveDrive.getMaximumChassisVelocity(),
        yInput * swerveDrive.getMaximumChassisVelocity()),
        omega,true,
        false);                 
    });
  }

  public Command driveAlignToHub(DoubleSupplier translationX, DoubleSupplier translationY){
    return run(() -> {
      double xInput = translationX.getAsDouble();
      double yInput = translationY.getAsDouble();

      xInput = -xInput;
      yInput = -yInput;

      Translation2d hub = getHubPosition();
      if (isRedAlliance()) {
        xInput = -xInput;
        yInput = -yInput;
      }

      Translation2d inputs = new Translation2d(xInput , yInput);
      inputs = SwerveMath.scaleTranslation(inputs, 0.3 * speedMultiplier);

      // Frente do robô apontada para o Hub
      Rotation2d targetAngle = hub.minus(getPose().getTranslation()).getAngle();

      double omega = swerveDrive.swerveController.headingCalculate(this.getHeading().getRadians(), targetAngle.getRadians());

      swerveDrive.drive(new Translation2d(inputs.getX() * swerveDrive.getMaximumChassisVelocity(),
                                          inputs.getY() * swerveDrive.getMaximumChassisVelocity()),
                        omega,
                        true,
                        false);                 
    });
  }

  public void setTranslation(Translation2d translation2d){
    Pose2d pose = new Pose2d(translation2d, getHeading());
    resetOdometry(pose);
  }

    public void driveFieldOriented(ChassisSpeeds velocity)
  {
    swerveDrive.driveFieldOriented(velocity);
  }

    // Função drive que chamamos em nossa classe de comando Teleoperado
  public void drive(Translation2d translation, double rotation, boolean fieldRelative) 
    {
      swerveDrive.drive(translation, rotation, fieldRelative, false);
    }

    // Função para obter a velocidade desejada a partir dos inputs do gamepad
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, double headingX, double headingY)
    {
      return swerveDrive.swerveController.getTargetSpeeds(xInput, yInput, headingX, headingY, 
      getHeading().getRadians());
    }

  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput) 
  {
    return new ChassisSpeeds(xInput, yInput, 0);
  }

  // Função que retorna a posição do robô (translação e ângulo), (Usado no autônomo)
  public Pose2d getPose()
  {
    return swerveDrive.getPose();
  }
  
  // Retorna a velocidade relativa ao campo
  public ChassisSpeeds getFieldVelocity()
  {
    return swerveDrive.getFieldVelocity();
  }

  // Retorna a configuração do swerve
  public SwerveDriveConfiguration getSwerveDriveConfiguration()
  {
    return swerveDrive.swerveDriveConfiguration;
  }

  // Retorna o objeto de controle, o qual é usado para acessar as velocidades máximas por exemplo
  public SwerveController getSwerveController() {
    return swerveDrive.getSwerveController();
  }

  // Ângulo atual do robô no campo (heading da odometria, o mesmo usado pelo YAGSL no field oriented)
  public Rotation2d getHeading() {
    return swerveDrive.getOdometryHeading();
  }

  public boolean isRedAlliance() {
    return DriverStation.getAlliance()
      .filter(a -> a == Alliance.Red)
      .isPresent();
  }

  // Hub da própria alliance (Blue enquanto a alliance não for conhecida)
  public Translation2d getHubPosition() {
    return isRedAlliance() ? RED_HUB_CENTER : BLUE_HUB_CENTER;
  }

  // Robô de costas para o piloto: 0° na Blue, 180° na Red
  public void zeroHeading() {
    Rotation2d forward = isRedAlliance() ? Rotation2d.k180deg : Rotation2d.kZero;
    resetOdometry(new Pose2d(getPose().getTranslation(), forward));
    holdCurrentHeading();
  }

  // Evita que o joystick de heading gire o robô para um ângulo antigo
  public void holdCurrentHeading() {
    swerveDrive.swerveController.lastAngleScalar = getHeading().getRadians();
  }

  // Reseta a odometria para uma posição indicada (Usado no autônomo)
  public void resetOdometry(Pose2d posicao) {
    swerveDrive.resetOdometry(posicao);
  }

  // Seta a velocidade do chassi (Usado no autônomo)
  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds) {
    swerveDrive.setChassisSpeeds(chassisSpeeds);
  }

  public void setMotorBrake(boolean brake)
  {
    swerveDrive.setMotorIdleMode(brake);
  }

  public ChassisSpeeds getRobotVelocity()
  {
    return swerveDrive.getRobotVelocity();
  }

    public Command getAutonomousCommand(String pathName, boolean setOdomToStart)
  {
    // Create a path following command using AutoBuilder. This will also trigger event markers.
    return new PathPlannerAuto(pathName);

  }

  public void stopRobot(){
    drive(new Translation2d(0.0 , 0.0), 0, true);
    swerveDrive.setChassisSpeeds(new ChassisSpeeds(0, 0, 0));
  }

  public void setSpeedMultiplier(double multiplier){
    speedMultiplier = multiplier;
  }

}