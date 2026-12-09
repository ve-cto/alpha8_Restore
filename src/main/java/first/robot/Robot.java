// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.RobotState;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.RobotController;

import first.robot.Telemetry;

import com.ctre.phoenix6.swerve.SwerveRequest;

import first.robot.generated.TunerConstants;
import first.robot.mechanisms.CommandSwerveDrivetrain;
import first.robot.mechanisms.Feeder;
import first.robot.mechanisms.Led;
import first.robot.mechanisms.Stopper;
import first.robot.util.BetterAlerts;
import first.robot.util.CANUtil;
import first.robot.mechanisms.Shooter;

import static org.wpilib.units.Units.*;

public class Robot extends OpModeRobot {
	public CANUtil kCANUtil = CANUtil.getInstance();
	public Feeder m_feeder = new Feeder();
	public Stopper m_stopper = new Stopper();
	public CommandSwerveDrivetrain m_drivetrain = TunerConstants.createDrivetrain();
	public Led m_led = new Led();
	public Shooter m_shooter = new Shooter();
	private BetterAlerts bAlerts = BetterAlerts.getInstance();

	private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
	private double MaxAngularRate = RotationsPerSecond.of(Constants.Swerve.kMaxAngularRps).in(RadiansPerSecond); // max angular velocity

	private final SwerveRequest swerveIdle = new SwerveRequest.Idle();
	private final Telemetry logger = new Telemetry(MaxSpeed);

	private Trigger t_enabled = new Trigger(() -> RobotState.isEnabled());
	private Trigger t_estopped = new Trigger(() -> RobotState.isEStopped());
	private Trigger t_dsattached = new Trigger(() -> RobotState.isDSAttached());
	private Trigger t_rslstate = new Trigger(() -> RobotController.getRSLState());
	private Trigger t_brownedout = new Trigger(() -> RobotController.isBrownedOut());
	// RobotModeTriggers provides that of Disabled, Teleop, Auto, and Util.

	public Robot() {
		m_led.setDefaultCommand(m_led.handleDefault());

		t_dsattached.onTrue(m_led.flasher.startFlashing(Constants.Led.StatusList.DSCONNECTED, 1, 0.75));
        t_dsattached.onFalse(m_led.flasher.startFlashing(Constants.Led.StatusList.DSDISCONNECTED, 1, 0.75));

		t_estopped.onTrue(m_led.estop());

		RobotModeTriggers.disabled().whileTrue(
			m_drivetrain.applyRequest(() -> swerveIdle)  
		);

		m_drivetrain.registerTelemetry(logger::telemeterize);
	}

	@Override
	public void robotPeriodic() {
		Scheduler.getDefault().run();
		kCANUtil.periodic();
		m_feeder.periodic();
		m_stopper.periodic();
		m_led.periodic();
		m_shooter.periodic();
		// Epilogue.update(this);
	}
}
