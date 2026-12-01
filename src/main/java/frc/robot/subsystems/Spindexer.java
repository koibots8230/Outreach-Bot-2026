package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SpindexerConstants;

@Logged
public class Spindexer extends SubsystemBase {
  @NotLogged private final SparkMax motor;
  @NotLogged private final SparkMaxConfig config;
  @NotLogged private final SparkClosedLoopController motorController;

  @NotLogged private final RelativeEncoder encoder;

  private AngularVelocity setpoint;
  private AngularVelocity velocity;

  private Current current;
  private Voltage appliedVoltage;

  public Spindexer() {
    motor = new SparkMax(SpindexerConstants.MOTOR_ID, MotorType.kBrushless);

    config = new SparkMaxConfig();
    config.idleMode(IdleMode.kBrake);

    config.inverted(false);
    motorController = motor.getClosedLoopController();
    config.smartCurrentLimit((int) SpindexerConstants.CURRENT_LIMIT.in(Amps));
    config.closedLoop.p(0.0007);
    config.closedLoop.outputRange(0.0, 1.0);
    
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    encoder = motor.getEncoder();

    setpoint = RPM.of(0);
    velocity = RPM.of(0);

    current = Amps.of(0);
    appliedVoltage = Volts.of(0);
  }

  @Override
  public void periodic() {
    current = Amps.of(motor.getOutputCurrent());
    velocity = RPM.of(encoder.getVelocity());
    appliedVoltage = Volts.of(motor.getAppliedOutput() * motor.getBusVoltage());
  }

  @Override
  public void simulationPeriodic() {
    velocity = setpoint;
  }

  private void setVelocity(AngularVelocity velocity) {
    //motorController.setSetpoint(velocity.in(RPM), ControlType.kVelocity);
    motor.set(-velocity.in(RPM));
    System.out.println("Spindexer Voltage: " + velocity.in(RPM)*-1.0);

    setpoint = velocity;
  }

  public Command setVelocityCommand(AngularVelocity velocity) {
    return Commands.runOnce(() -> this.setVelocity(velocity), this);
  }
}
