package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import swervelib.math.Matter;
import swervelib.math.SwerveMath;

public final class Constants {
  public static final class Dimensoes {
    public static final double LOOP_TIME = 0.13;
    public static final double ROBOT_MASS = 45;
    public static final double MAX_SPEED = 2.0;
    private static final Translation2d FURTHEST_MODULE_POSE = new Translation2d(Units.inchesToMeters(11.3), Units.inchesToMeters(11.3));
    public static final double MAX_ANGULAR_SPEED = SwerveMath.calculateMaxAngularVelocity(MAX_SPEED, FURTHEST_MODULE_POSE.getX(), FURTHEST_MODULE_POSE.getY());

    //Posições do centro de massa
    private static final double xMass = 0;
    private static final double yMass = 0;
    private static final double zMass = .08;

    // Centro de massa do chassi
    public static final Matter CHASSIS = new Matter(new Translation3d(xMass, yMass, (zMass)), ROBOT_MASS);
   }

    public static final class Controle {
      public static final int xboxControle = 0;

      public static final int xboxControleSub = 1;
      
      public static final double DEADBAND = 0.1;
    }

    public static final class SwerveConfigs {
      // variável que ativa o PID para controlar a orientação do robô (PID tunado no json)
      public static final boolean headingCorrection = true;
      // true para correção de aceleração
      public static final boolean accelCorrection = false;
      // constante para diminuir o input do joystick (0 < multiplicadorRotacional <= 1)
      public static final double multiplicadorRotacional = 0.8;
      // constante para diminuir o input do joystick (y)
      public static final double multiplicadorTranslacionalY = 0.7;
      // constante para diminuir o input do joystick (x)
      public static final double multiplicadorTranslacionalX = 0.7;
      public static final double TURN_CONSTANT = 0.75;
      // variável que ativa a coração para resolver problema de "skew"
      public static final boolean usarCorrecaoDesvioVelocidadeAngular = false;
      // constante que corrije o skew (de -0.15 - 0.15) ESSA VARIÁVEL DEVE SER TUNADA PARA SEU ROBÔ
      public static final double coeficienteCorecaoAngVel = 4;
    }

    public static final class MapConstants {
      public static final Translation2d BLUE_HUB_CENTER = new Translation2d(4.625, 4.030);
      public static final Translation2d RED_HUB_CENTER = new Translation2d(11.920, 4.030);

      public static final Translation2d BLUE_TOWER = new Translation2d(1.0, 3.7);
      public static final Translation2d RED_TOWER = new Translation2d(15.5, 4.3);
    }
}