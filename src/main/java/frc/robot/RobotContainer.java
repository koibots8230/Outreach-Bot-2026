package frc.robot;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.RobotConstants;
import frc.robot.commands.*;
import frc.robot.subsystems.*;

@Logged
public class RobotContainer {
  @NotLogged private final XboxController xboxController;
  @NotLogged private final GenericHID operator;
  private final Swerve swerve;
  private final Spindexer spindexer;
  private final TowerIndexer towerIndexer;
  private final Intake intake;
  private final intakeSlide intakeSlide;

  public RobotContainer() {
    xboxController = new XboxController(RobotConstants.CONTROLLER_PORT);
    operator = new GenericHID(1);
    spindexer = new Spindexer();
    towerIndexer = new TowerIndexer();
    intake = new Intake();
    swerve = new Swerve();
    intakeSlide = new intakeSlide();

    configureBindings();
    setIsBlue();
    defaultCommands();
  }

  private void configureBindings() {
    Trigger intakeButton = new Trigger(() -> xboxController.getLeftTriggerAxis() > 0.15);
    intakeButton.onTrue(IntakeCommands.startIntake(spindexer, intake, intakeSlide));
    intakeButton.onFalse(IntakeCommands.stopIntake(spindexer, intake, intakeSlide));

    Trigger intakeReverse = new Trigger(() -> xboxController.getRightTriggerAxis() > 0.15);
    intakeReverse.onTrue(IntakeCommands.reverseIntake(spindexer, intake, intakeSlide));
    intakeReverse.onFalse(IntakeCommands.stopIntake(spindexer, intake, intakeSlide));

    // Trigger shootTrigger = new Trigger(() -> operator.getRawButton(2));
    Trigger shootTrigger = new Trigger(() -> xboxController.getBButton());
    shootTrigger.onTrue(ShootingCommands.shoot(spindexer, towerIndexer));
    shootTrigger.onFalse(ShootingCommands.stopShoot(spindexer, towerIndexer));

    Trigger zeroSlide = new Trigger(() -> xboxController.getAButton());
    zeroSlide.onTrue(intakeSlide.zeroSlideCommand());

    Trigger testSlide = new Trigger(() -> xboxController.getXButton());
    testSlide.onTrue(intakeSlide.setIntakePositionCommand(5));
  }

  private void defaultCommands() {
    swerve.setDefaultCommand(
        swerve.driveCommand(
            () -> -xboxController.getLeftY(),
            () -> -xboxController.getLeftX(),
            () -> -xboxController.getRightX()));
  }

  public void setIsBlue() {
    swerve.setIsBlue(DriverStation.getAlliance().map(a -> a == Alliance.Blue).orElse(false));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
