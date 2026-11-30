// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;

public final class Constants {
  public static class RobotConstants {
    public static final int CONTROLLER_PORT = 0;

    public static final double DRIVETRAIN_LENGTH = Units.inchesToMeters(27);
    public static final double DRIVETRAIN_WIDTH = Units.inchesToMeters(27);

    public static final Time CLOCK_SPEED = Seconds.of(0.02);
  }

  public static class SpindexerConstants {
    public static final AngularVelocity INTAKE_VELOCITY = RPM.of(120);
    public static final AngularVelocity SHOOTING_VELOCITY = RPM.of(240);
    public static final AngularVelocity REVERSE_VELOCITY = RPM.of(-120);
    public static final Current CURRENT_LIMIT = Amps.of(60);

    public static final int MOTOR_ID = 5;
  }

  public static class TowerIndexerConstants {
    public static final AngularVelocity VELOCITY = RPM.of(240);
    public static final Current CURRENT_LIMIT = Amps.of(60);

    public static final int MOTOR_ID = 9;
  }
  
  public class IntakeConstants {
    public static final AngularVelocity INTAKE_VELOCITY = RPM.of(500);
    public static final AngularVelocity REVERSE_VELOCITY = RPM.of(-250);
    public static final Current CURRENT_LIMIT = Amps.of(60);

    public static final int TOP_MOTOR_ID = 11;
    public static final int BOTTOM_MOTOR_ID = 12;
  }
}
