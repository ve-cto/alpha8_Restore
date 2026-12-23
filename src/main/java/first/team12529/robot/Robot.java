// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.team12529.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.swerve.SwerveRequest;

import first.team12529.robot.Telemetry;
import first.team12529.robot.generated.TunerConstants;
import first.team12529.robot.mechanisms.Arm;
import first.team12529.robot.mechanisms.CommandSwerveDrivetrain;
import first.team12529.robot.mechanisms.Elevator;
import first.team12529.robot.mechanisms.Feeder;
import first.team12529.robot.mechanisms.HoodedShooter;
import first.team12529.robot.mechanisms.Intake;
import first.team12529.robot.mechanisms.Led;
import first.team12529.robot.mechanisms.Shooter;
import first.team12529.robot.mechanisms.Stopper;
import first.team12529.robot.util.BetterAlerts;
import first.team12529.robot.util.CANUtil;
import first.team12529.robot.util.FieldMap;
import first.team12529.robot.util.OperatorConsole;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.RobotController;

import static org.wpilib.units.Units.*;

import java.util.function.Supplier;

public class Robot extends OpModeRobot {
	public CANUtil kCANUtil = CANUtil.getInstance();
	public Feeder m_feeder = new Feeder();
	public Stopper m_stopper = new Stopper();
	public CommandSwerveDrivetrain m_drivetrain = TunerConstants.createDrivetrain();
	public Led m_led = new Led();
	// public SimpleFlywheel m_flywheel = new SimpleFlywheel();
	public Shooter m_shooter = new Shooter();
	public HoodedShooter m_hood = new HoodedShooter();
	public OperatorConsole operatorConsole = OperatorConsole.getInstance();
	public Intake m_intake = new Intake();
	public FieldMap fieldMap = new FieldMap();
	public Elevator m_elevator = new Elevator();
	public Arm m_arm = new Arm(); 

	private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
	private double MaxAngularRate = RotationsPerSecond.of(Constants.Swerve.kMaxAngularRps).in(RadiansPerSecond); // max angular velocity

	private final SwerveRequest swerveIdle = new SwerveRequest.Idle();
	private final Telemetry logger = new Telemetry(MaxSpeed);

	private Trigger t_enabled = new Trigger(() -> RobotState.isEnabled());
	private Trigger t_estopped = new Trigger(() -> RobotState.isEStopped());
	private Trigger t_dsattached = new Trigger(() -> RobotState.isDSAttached());
	private Trigger t_rslstate = new Trigger(() -> RobotController.getRSLState());
	private Trigger t_brownedout = new Trigger(() -> RobotController.isBrownedOut());
	
	public Robot() {
		m_led.setDefaultCommand(m_led.handleDefault());
		t_dsattached.onTrue(m_led.flasher.startFlashing(Constants.Led.StatusList.DSCONNECTED, 1, 0.75));
        t_dsattached.onFalse(m_led.flasher.startFlashing(Constants.Led.StatusList.DSDISCONNECTED, 1, 0.75));
		t_estopped.onTrue(m_led.estop());

		t_dsattached.whileFalse(
			operatorConsole.report(0, 2)	
		);
		RobotModeTriggers.disabled().and(t_estopped.negate()).whileTrue(
			operatorConsole.report(2, 2)
		);
		t_estopped.whileTrue(
			operatorConsole.report(1, 1)
		);
		RobotModeTriggers.autonomous().and(t_enabled).whileTrue(
			operatorConsole.report(3, 0)
		);
		RobotModeTriggers.teleop().and(t_enabled).whileTrue(
			operatorConsole.report(4, 0)
		);

		RobotModeTriggers.disabled().whileTrue(
			m_drivetrain.applyRequest(() -> swerveIdle)  
		);
		
		m_drivetrain.registerTelemetry(logger::telemeterize);

		// m_flywheel.addDevice("ShooterL", Constants.Hardware.kShooterLId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive, 1);
		// m_flywheel.addDevice("ShooterR", Constants.Hardware.kShooterRId, new CANBus(CANPort.CAN_S0), InvertedValue.CounterClockwise_Positive, 1);
		// m_flywheel.setGains(2, 0, 0, 0, 0);
		m_shooter.setGains(2, 0, 0, 0, 0);
	}

	@Override
	public void robotPeriodic() {
		Scheduler.getDefault().run();
		kCANUtil.periodic();
		m_feeder.periodic();
		m_stopper.periodic();
		m_led.periodic();
		// m_shooter.periodic();
		// m_flywheel.periodic();
		m_shooter.periodic();
		m_hood.periodic();
		operatorConsole.periodic();
		m_intake.periodic();
		m_shooter.periodic();
		// Epilogue.update(this);
		m_elevator.periodic();
		m_arm.periodic();
	}

	@Override
	public void simulationPeriodic() {
		// m_flywheel.simulationPeriodic();
		m_shooter.simulationPeriodic();
		m_hood.simulationPeriodic();
		m_feeder.simulationPeriodic();
		m_intake.simulationPeriodic();
		m_elevator.simulationPeriodic();
		m_arm.simulationPeriodic();
	}
}
