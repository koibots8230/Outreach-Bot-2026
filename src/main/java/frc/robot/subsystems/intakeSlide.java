package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLimitSwitch;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.LimitSwitchConfig.Type;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.intakeSlideConstants;

@Logged
public class intakeSlide extends SubsystemBase {
  @NotLogged private SparkMax slideMotor;
  @NotLogged private SparkMaxConfig slideMotorConfig;
  @NotLogged private RelativeEncoder slideEncoder;
  @NotLogged private SparkClosedLoopController closedLoopController;
  @NotLogged private final SparkLimitSwitch limitSwitch;
  @NotLogged private final TrapezoidProfile tProfile;
  @NotLogged private TrapezoidProfile.State goalState;
  @NotLogged private TrapezoidProfile.State motorSetpoint;
  @NotLogged private final ElevatorFeedforward feedforward;

  private Current current;
  private Voltage voltage;
  private Distance position;

  public intakeSlide() {
    slideMotor = new SparkMax(intakeSlideConstants.MOTOR_ID, SparkMax.MotorType.kBrushless);
    slideEncoder = slideMotor.getEncoder();
    closedLoopController = slideMotor.getClosedLoopController();
    limitSwitch = slideMotor.getForwardLimitSwitch();

    slideMotorConfig = new SparkMaxConfig();
    slideMotorConfig.idleMode(IdleMode.kBrake);
    slideMotorConfig.encoder.positionConversionFactor(intakeSlideConstants.CONVERSION_FACTOR);

    slideMotorConfig.limitSwitch.forwardLimitSwitchType(Type.kNormallyOpen);

    slideMotorConfig
        .closedLoop
        .p(intakeSlideConstants.PID_GAINS.kp)
        .i(intakeSlideConstants.PID_GAINS.ki)
        .d(intakeSlideConstants.PID_GAINS.kd);

    slideMotor.configure(
        slideMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    feedforward =
        new ElevatorFeedforward(
            intakeSlideConstants.FEEDFORWARD_GAINS.ks,
            intakeSlideConstants.FEEDFORWARD_GAINS.kv,
            intakeSlideConstants.FEEDFORWARD_GAINS.ka);

    tProfile =
        new TrapezoidProfile(
            new TrapezoidProfile.Constraints(
                intakeSlideConstants.MAX_VELOCITY, intakeSlideConstants.MAX_ACCELERATION));
    goalState = new TrapezoidProfile.State(0, 0);
    motorSetpoint = new TrapezoidProfile.State(0, 0);
  }

  @Override
  public void periodic() {
    current = Current.ofBaseUnits(slideMotor.getOutputCurrent(), Amps);
    voltage = Voltage.ofBaseUnits(slideMotor.getAppliedOutput() * slideMotor.getBusVoltage(), Volts);
    
    position = Meters.of(slideEncoder.getPosition());

    motorSetpoint =
        tProfile.calculate(RobotConstants.CLOCK_SPEED.in(Seconds), motorSetpoint, goalState);
     
    closedLoopController.setSetpoint(
      motorSetpoint.position, 
      ControlType.kPosition, 
      ClosedLoopSlot.kSlot0, 
      feedforward.calculate(motorSetpoint.velocity));      
  }

  public void setIntakePosition(double targetPosition) {
    System.out.println("Setting intake position: " + targetPosition);
    goalState = new TrapezoidProfile.State(targetPosition, 0);
  }

  public Command setIntakePositionCommand(double targetPosition) {
    return Commands.runOnce(() -> 
        setIntakePosition(targetPosition),
        this);
  }

  public Command setZero() {
    return Commands.runOnce(() -> {slideEncoder.setPosition(0.0);
    goalState = new TrapezoidProfile.State(0.0, 0);
    motorSetpoint = new TrapezoidProfile.State(0.0, 0.0);}, this);
  }

  public Command stopSlide() {
    return Commands.runOnce(slideMotor::stopMotor, this);
  }

  public boolean atForwardLimit() {
    return limitSwitch.isPressed();
  }

  public void zeroEncoder() {
    slideEncoder.setPosition(0.0);
    goalState = new TrapezoidProfile.State(0.0, 0);
    motorSetpoint = new TrapezoidProfile.State(0.0, 0.0);
  }

  public Command zeroSlideCommand() {
    return Commands.sequence(
        Commands.run(() -> slideMotor.setVoltage(-1.5), this)
              .until(this::atForwardLimit)
              .withTimeout(3.0),
        Commands.runOnce(() -> {
              if (atForwardLimit()) {
                zeroEncoder();
              }
            },
            this),
        Commands.runOnce(() -> slideMotor.setVoltage(0), this));
    }
}