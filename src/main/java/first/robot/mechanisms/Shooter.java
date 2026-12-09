// MIT License
//
// Copyright (c) 2026 - FRC 12529 (Lucas Fletcher)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

package first.robot.mechanisms;

import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.io.File;
import java.lang.System.Logger.Level;
import java.nio.file.Path;
import java.util.Queue;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.CANAPITypes.CANManufacturer;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.LinearSystemSim;
import org.wpilib.system.Filesystem;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.AudioConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.ffi.StatusSignalNative.return_values_t;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

// import org.wpilib.math.system.plant.LinearSystemId;
// import edu.wpi.first.wpilibj.Alert.AlertType;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.FunctionalCommand;
// import edu.wpi.first.wpilibj2.command.SubsystemBase;
import first.robot.Constants;
import first.robot.util.BetterAlerts;
// import first.robot.Telemetry;
import first.robot.util.CANUtil;

public class Shooter implements Mechanism {
	private final TalonFX m_shooterL;
	private final TalonFX m_shooterR;
	private BetterAlerts bAlerts = BetterAlerts.getInstance();
	// private final TalonFXSimState s_shooterL;
	// private final TalonFXSimState s_shooterR;

	private boolean isCommanded = false;
	private double shooterLRPM;
	private double kp;
	private double ki;
	private double kd;
	private double ffslope;
	private double ffoffset;
	private double shooterRRPM;
	private double mechanismVelocityAv;
	private double mechanismVelocityHistoryAv;
	private double closedLoopCalculatedOutput;
	private double setpoint = 0;
	private double motorsVelocityAv;
	private Queue<Double> mechanismVelocityAvHistory = new ArrayBlockingQueue<>(10);

	private Slot0Configs slot0Configs = new Slot0Configs();
	final VelocityVoltage m_request = new VelocityVoltage(0).withSlot(0);

	// Alert alertSetBeyondMaximumSpeed = new Alert("Shooter setpoint is above
	// maximum attainable speed, reducing.", AlertType.kWarning);

	private final CANUtil kCANUtil = CANUtil.getInstance();
	// private Orchestra och = new Orchestra();
	
	public Shooter() {
		m_shooterL = new TalonFX(Constants.Hardware.kShooterLId, new CANBus(CANPort.CAN_S0));
		m_shooterR = new TalonFX(Constants.Hardware.kShooterRId, new CANBus(CANPort.CAN_S0));

		// och.addInstrument(m_shooterL);
		// och.addInstrument(m_shooterR);
		// Path musicPath = Filesystem.getDeployDirectory().toPath().resolve("charge141.chrp");
		// String cleanPath = musicPath.toAbsolutePath().toString().replace("\\", "/");
		// StatusCode status = och.loadMusic(cleanPath);
		// if (!status.isOK()) {
		// 	bAlerts.newAlert("Orchestra initialisation failed with following description: " + status.getDescription(), Alert.Level.MEDIUM);
		// }

		kCANUtil.registerDevice("m_shooterL", Constants.Hardware.kShooterLId, CANUtil.DeviceType.TalonFX, m_shooterL);
		kCANUtil.registerDevice("m_shooterR", Constants.Hardware.kShooterRId, CANUtil.DeviceType.TalonFX, m_shooterR);

		Telemetry.log("Shooter/kp", 0.2);
		Telemetry.log("Shooter/ki", 0.0);
		Telemetry.log("Shooter/kd", 0);
		Telemetry.log("Shooter/ffslope", 0.00195);
		Telemetry.log("Shooter/ffoffset", 0);
		Telemetry.log("Shooter/presetspeed", 3200);

		if (RobotBase.isSimulation()) {
			Telemetry.log("Shooter/kp", 0.5);
			Telemetry.log("Shooter/ki", 0.5);
			Telemetry.log("Shooter/kd", 0);
		}
		this.updateMotorConfigs();
	}

	boolean t = false;

	public void periodic() {
		this.shooterLRPM = (m_shooterL.getRotorVelocity().getValue().in(RotationsPerSecond) * 60);
		this.shooterRRPM = (m_shooterR.getRotorVelocity().getValue().in(RotationsPerSecond) * 60);

		this.motorsVelocityAv = (-this.shooterLRPM + this.shooterRRPM) / 2;
		this.mechanismVelocityAv = ((-this.shooterLRPM + this.shooterRRPM) / 2) * Constants.Shooter.kControlRatio;

		if (this.mechanismVelocityAvHistory.size() >= 10) {
			mechanismVelocityAvHistory.poll();
		}
		mechanismVelocityAvHistory.add(this.mechanismVelocityAv);
		this.mechanismVelocityHistoryAv = mechanismVelocityAvHistory.stream().mapToDouble(Double::doubleValue).average()
				.orElse(0.0);

		Telemetry.log("Shooter/isAtSetpoint", isAtSetpoint());
		Telemetry.log("Shooter/Setpoint", this.setpoint);
		Telemetry.log("Shooter/shooterLRPM", this.shooterLRPM);
		Telemetry.log("Shooter/shooterRRPM", this.shooterRRPM);
		Telemetry.log("Shooter/mechanismVelocityAv", this.mechanismVelocityAv);
		Telemetry.log("Shooter/motorsVelocityAv", this.motorsVelocityAv);
		Telemetry.log("Shooter/ShooterOutput", this.closedLoopCalculatedOutput);
		// this.kp = SmartDashboard.getNumber("Shooter/kp", 0);
		// this.ki = SmartDashboard.getNumber("Shooter/ki", 0);
		// this.kd = SmartDashboard.getNumber("Shooter/kd", 0);

		// this.ffslope = SmartDashboard.getNumber("Shooter/ffslope", 0);
		// this.ffoffset = SmartDashboard.getNumber("Shooter/ffoffset", 0);
	}

	/*
	 * Update motor configurations with new PID values as seen from SmartDashboard.
	 */
	public void updateMotorConfigs() {
		// slot0Configs.kP = SmartDashboard.getNumber("Shooter/kp", 0);
		// slot0Configs.kI = SmartDashboard.getNumber("Shooter/ki", 0);
		// slot0Configs.kD = SmartDashboard.getNumber("Shooter/kd", 0);
		m_shooterL.getConfigurator().apply(slot0Configs);
		m_shooterR.getConfigurator().apply(slot0Configs);
	}

	/**
	 * Run the two shooter motors at a given percentage output.
	 * 
	 * @param speed Percentage output in the range of (-1 <= x <= 1)
	 * @implNote Left motor is inverted
	 */
	public void run(double speed) {
		m_shooterL.setThrottle(-speed);
		m_shooterR.setThrottle(speed);
	}

	/**
	 * Calculate required feedforward.
	 * 
	 * @param rotationsPerMinute Value to calculate feedforward for
	 * @return Output feedforward
	 */
	public double calculateFeedforward(double rotationsPerMinute) {
		// double ff = (0.000688 * rotationsPerMinute + 0.0052);
		// double ff = (0.000075* rotationsPerMinute + 0);
		double ff = (this.ffslope * rotationsPerMinute + this.ffoffset);
		return ff;
	}

	/**
	 * Runs the shooter at a given setpoint utilizing closed-loop control.
	 * 
	 * @param rpm Target setpoint in rotations-per-minute.
	 */
	public void runRPM(DoubleSupplier rpm) {
		double rotationsPerMinute = rpm.getAsDouble();
		this.isCommanded = true;
		this.setpoint = rotationsPerMinute;
		if (rotationsPerMinute * Constants.Shooter.kControlRatio >= Constants.Hardware.kMaxKrakenFreeSpeed) {
			// DriverStation.reportWarning(String.format("WARN: Shooter setpoint %s is
			// greater than maximum attainable motor speed.", rotationsPerMinute), false);
			// alertSetBeyondMaximumSpeed.setText(String.format("Shooter setpoint %s RPM is
			// greater than maximum attainable motor speed. Reducing to %s.",
			// rotationsPerMinute, Constants.Hardware.kMaxKrakenFreeSpeed));
			// alertSetBeyondMaximumSpeed.set(true);
		} else {
			// alertSetBeyondMaximumSpeed.set(false);
		}
		double feedforward = calculateFeedforward(rotationsPerMinute);

		m_shooterL.setControl(m_request.withVelocity(-rotationsPerMinute / 60).withFeedForward(-feedforward));
		m_shooterR.setControl(m_request.withVelocity(rotationsPerMinute / 60).withFeedForward(feedforward));
	}

	/*
	 * Stop the motors.
	 */
	public void stop() {
		this.isCommanded = false;
		m_shooterL.stopMotor();
		m_shooterR.stopMotor();
		// alertSetBeyondMaximumSpeed.set(false);
	}

	/*
	 * Stop the motors.
	 */
	public void coast() {
		this.isCommanded = false;
		m_shooterL.setThrottle(0);
		m_shooterR.setThrottle(0);
		// alertSetBeyondMaximumSpeed.set(false);
	}

	/**
	 * Reset the shooter's PID controller and setpoint.
	 * 
	 * @implNote Should be called on runRPM finish / interrupt.
	 */
	public void reset() {
		this.closedLoopCalculatedOutput = 0;
		this.setpoint = 0;
	}

	/**
	 * Get the current setpoint of the Shooter
	 * 
	 * @return Current setpoint in rotations-per-minute
	 */
	public double getSetpoint() {
		return this.setpoint;
	}

	/**
	 * Get whether the shooter is within deadband of the target setpoint.
	 * 
	 * @return If the current absolute shooter velocity is within the deadband
	 *         defined in {@link Constants.Shooter}
	 */
	public boolean isAtSetpoint() {
		if (Math.abs(this.setpoint - this.mechanismVelocityHistoryAv) <= Constants.Shooter.setpointDeadband) {
			return true;
		} else {
			return false;
		}
	}

	/**
	 * Get the current shooter setpoint relative to the target setpoint for use with
	 * {@link frc.robot.subsystems.Led}.
	 * 
	 * @return Current shooter setpoint relative to the target setpoint
	 */
	public DoubleSupplier getLedProgressMark() {
		double lowerDB = 1000;
		double upperDB = 333;
		// upperDB = (lowerDB - (ledMarkerPercentage * lowerDB)) / ledMarkerPercentage;
		return () -> {
			double diff = this.mechanismVelocityAv - this.setpoint;
			double normal = (diff + lowerDB) / (lowerDB + upperDB);
			return normal;
		};
	}

	/**
	 * Get the current averaged velocity of the shooter.
	 * 
	 * @return Current averaged velocity of the shooter
	 */
	public DoubleSupplier getMechanismVelocityAv() {
		return () -> this.mechanismVelocityAv;
	}

	/**
	 * Get whether the shooter is within deadband of the target setpoint.
	 * 
	 * @return Trigger for whether the shooter is at setpoint. Calls
	 *         {@link #isAtSetpoint()}
	 */
	public Trigger atSetpoint() {
		return new Trigger(() -> this.isAtSetpoint());
	}

	/**
	 * Get whether or not a non-zero control is given to the shooter motors.
	 * 
	 * @return Trigger for if the shooter is actively given non-zero controls
	 */
	public Trigger isCommanded() {
		return new Trigger(() -> this.isCommanded);
	}

	/**
	 * Run the two shooter motors at a given percentage output.
	 * 
	 * @param speed Percentage output in the range of (-1 <= x <= 1)
	 */
	public Command runPercentageCommand(DoubleSupplier percentage, double min, double max) {
		return run(coroutine -> {
			reset();
			while (true) {
				double r = min + percentage.getAsDouble() * (max - min);
				this.runRPM(() -> r);
				coroutine.yield();
			}
		}).whenCanceled(
				() -> {
					reset();
					coast();
				}).named("Shooter.runPercentageCommand");
	}

	/**
	 * Runs the shooter at a given setpoint utilizing closed-loop control.
	 * 
	 * @param rpm Target setpoint in rotations-per-minute.
	 */
	public Command runRPMCommand(DoubleSupplier rpm) {
		// return new FunctionalCommand(
		// () -> reset(), // initialize
		// () -> runRPM(rpm), // execute
		// interrupted -> reset(), // end (with interrupted flag)
		// () -> false, // isFinished (never finishes on its own)
		// this // requirements
		// );
		return run(coroutine -> {
			reset();
			while (true) {
				runRPM(rpm);
				coroutine.yield();
			}
		}).whenCanceled(() -> {
			reset();
		}).named("Shooter.runRPMCommand");
	}

	/**
	 * Stop the motors.
	 */
	public Command brakeCommand() {
		return run(coroutine -> {
			while (true) {
				stop();
				coroutine.yield();
			}
		}).named("Shooter.brakeCommand");
	}

	/**
	 * Stop the motors.
	 */
	public Command coastCommand() {
		return run(coroutine -> {
			while (true) {
				coast();
				coroutine.yield();
			}
		}).named("Shooter.coastCommand");
	}

	// Simulation
	// -----------------------------------------------------------------------------------------------------------------------------------------------------
	// #region Simulation
	// private final DCMotorSim m_motorSimModelL = new DCMotorSim(
	// 		LinearSystemId.createDCMotorSystem(
	// 				DCMotor.getKrakenX60Foc(1), 0.001, 1),
	// 		DCMotor.getKrakenX60Foc(1));

	// private final DCMotorSim m_motorSimModelR = new DCMotorSim(
	// 		LinearSystemId.createDCMotorSystem(
	// 				DCMotor.getKrakenX60Foc(1), 0.001, 1),
	// 		DCMotor.getKrakenX60Foc(1));

	// public void simulationInit() {
	// 	var s_shooterL = m_shooterL.getSimState();
	// 	s_shooterL.setMotorType(TalonFXSimState.MotorType.KrakenX60);

	// 	var s_shooterR = m_shooterR.getSimState();
	// 	s_shooterR.setMotorType(TalonFXSimState.MotorType.KrakenX60);
	// }

	// public void simulationPeriodic() {
	// 	var s_shooterL = m_shooterL.getSimState();
	// 	var s_shooterR = m_shooterR.getSimState();
	// 	s_shooterL.setSupplyVoltage(RobotController.getBatteryVoltage());
	// 	s_shooterR.setSupplyVoltage(RobotController.getBatteryVoltage());

	// 	// get the motor voltage of the left shooter
	// 	var motorVoltageL = s_shooterL.getMotorVoltageMeasure();
	// 	m_motorSimModelL.setInputVoltage(motorVoltageL.in(Volts));
	// 	m_motorSimModelL.update(0.020); // assume 20 ms loop time

	// 	// get the motor voltage of the right shooter
	// 	var motorVoltageR = s_shooterR.getMotorVoltageMeasure();
	// 	m_motorSimModelR.setInputVoltage(motorVoltageR.in(Volts));
	// 	m_motorSimModelR.update(0.020); // assume 20 ms loop time

	// 	// apply the new rotor position and velocity to the motors;
	// 	s_shooterL.setRawRotorPosition(m_motorSimModelL.getAngularPosition());
	// 	s_shooterL.setRotorVelocity(m_motorSimModelL.getAngularVelocity());
	// 	s_shooterR.setRawRotorPosition(m_motorSimModelR.getAngularPosition());
	// 	s_shooterR.setRotorVelocity(m_motorSimModelR.getAngularVelocity());
	// }
	// #endregion Simulation
}
