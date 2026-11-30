package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.*;
import frc.robot.subsystems.Spindexer;
import frc.robot.subsystems.intakeSlide;

public class IntakeCommands {
  public static Command startIntake(Spindexer spindexer) {
    return Commands.sequence(
        intakeSlide.setIntakePositionCommand(intakeSlideConstants.EXTENDED_POSITION),
        spindexer.setVelocityCommand(SpindexerConstants.INTAKE_VELOCITY));
  }

  public static Command reverseIntake(Spindexer spindexer) {
    return Commands.sequence(
        intakeSlide.setIntakePositionCommand(intakeSlideConstants.RETRACTED_POSITION),
        spindexer.setVelocityCommand(SpindexerConstants.REVERSE_VELOCITY));
  }

  public static Command stopIntake(Spindexer spindexer) {
    return Commands.sequence(
        spindexer.setVelocityCommand(0.0),
        intakeSlide.setIntakePositionCommand(intakeSlideConstants.RETRACTED_POSITION));
  }
}
