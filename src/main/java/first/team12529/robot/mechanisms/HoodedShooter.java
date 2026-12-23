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

package first.team12529.robot.mechanisms;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.function.Supplier;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.team12529.robot.Constants;
import first.team12529.robot.util.BetterAlerts;
import first.team12529.robot.util.CANUtil;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Time;
import org.wpilib.util.Alert.Level;

public class HoodedShooter implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance();
    private final BetterAlerts bAlerts = BetterAlerts.getInstance();

    private CANBus canbus = new CANBus(CANPort.CAN_S0);
    private TalonFX m_hood = new TalonFX(Constants.Hardware.kHoodId, canbus);
    private DigitalInput s_endstop = new DigitalInput(Constants.Hardware.kHoodEndstopId); 
    private double ratio = 3; // motor rotations -> mechanism rotations (ie, x motor rotations -> 1 mechanism rotation)
    
    private PositionVoltage c_position = new PositionVoltage(Degrees.of(0)).withSlot(0);
    private CoastOut c_coast = new CoastOut();

    private LinearFilter mechanismAngleFilter = LinearFilter.movingAverage(5);
    private Angle mechanismAngleFiltered = Degrees.of(0);
    private Angle mechanismAngleSetpoint = Degrees.of(0);

    // private final int _alertid = bAlerts.newAlert("");

    private final TunableDouble tunablekP = Tunables.addDouble("HoodedShooter/kP", 1.0);
    private final TunableDouble tunablekI = Tunables.addDouble("HoodedShooter/kI", 0.0);
    private final TunableDouble tunablekD = Tunables.addDouble("HoodedShooter/kD", 0.0);
    private final TunableDouble tunablekG = Tunables.addDouble("HoodedShooter/kG", 0);
    private final TunableBoolean tunableApplyGains = Tunables.addBoolean("HoodedShooter/Apply Gains", false);

    public HoodedShooter() {
        kCANUtil.registerDevice("Hood", Constants.Hardware.kHoodId, canbus, CANUtil.DeviceType.TalonFX, m_hood);
        m_hood.setPosition(Degrees.of(0));
        simulationInit();
        
        setGains(tunablekP.get(), tunablekI.get(), tunablekD.get(), tunablekG.get());
    }

    public void periodic() {
        if (tunableApplyGains.getAsBoolean()) {
            tunableApplyGains.set(false);
            setGains(tunablekP.get(), tunablekI.get(), tunablekD.get(), tunablekG.get());
        }

        mechanismAngleFiltered = Degrees.of(mechanismAngleFilter.calculate(m_hood.getPosition().getValue().div(ratio).in(Degrees)));

        Telemetry.log("HoodedShooter/mechanismAngleFiltered", mechanismAngleFiltered.in(Degrees));
        Telemetry.log("HoodedShooter/mechanismAngleSetpoint", mechanismAngleSetpoint.in(Degrees));
        Telemetry.log("HoodedShooter/motorPosition", m_hood.getPosition().getValue().div(ratio).in(Degrees));
        Telemetry.log("HoodedShooter/motorVelocity", m_hood.getVelocity().getValue().div(ratio).in(RadiansPerSecond));
        Telemetry.log("HoodedShooter/motorVoltage", m_hood.getMotorVoltage().getValue().in(Volts));
        Telemetry.log("HoodedShooter/endstop", getEndstop());
        Telemetry.log("HoodedShooter/atSetpoint", isAtSetpoint(Degrees.of(5)).getAsBoolean());
    }
    
    public boolean setGains(double kP, double kI, double kD, double kG) {
        return applySlot0Configs(new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKG(kG));
    }

    private boolean applySlot0Configs(Slot0Configs config) {
        StatusCode status = m_hood.getConfigurator().apply(config);
        return status.isOK();
    }

    private StatusCode applyRequest(ControlRequest req) {
        return m_hood.setControl(req);
    }

    private void resetPosition() {
        if (m_hood.getPosition().isNear(Degrees.of(0), Degrees.of(1))) { // if the reading is within +-1 degree of clearence, ignore it.
            return;
        }
        m_hood.setPosition(Degrees.of(0));
    }

    public Angle getMechanismAngle() {
        return mechanismAngleFiltered;
    }
    
    public Angle getRawMechanismAngle() {
        return m_hood.getPosition().getValue().div(ratio);
    }

    public boolean getEndstop() {
        return s_endstop.get();
    }

    public StatusCode coast() {
        return applyRequest(c_coast);
    }

    public Angle getMechanismAngleSetpoint() {
        return mechanismAngleSetpoint;
    }

    public Trigger isAtSetpoint(Angle tolerance) {
        return new Trigger(() -> {
            return mechanismAngleSetpoint.isNear(getMechanismAngle(), tolerance);
        });
    }

    public Command gotoMechanismAngle(Supplier<Angle> angle) {
        return run(coroutine -> {
            while (true) {
                mechanismAngleSetpoint = angle.get();
                applyRequest(c_position.withPosition(mechanismAngleSetpoint.times(ratio)));
                coroutine.yield();
            }
        }).whenExited(
            () -> coast()
        ).named("HoodedShooter.gotoAngle");
    }

    public Command home(Time timeout) {
        return run(coroutine -> {
            mechanismAngleSetpoint = Degrees.of(0);
            // If we're in simulation, we can't really home, so we just reset.
            if (RobotBase.isSimulation()) {
                resetPosition();
                return;
            }

            // If the endstop is triggered, we don't need to move & can just reset.
            if (getEndstop()) {resetPosition(); return;}

            final double timeoutSeconds = timeout.in(Seconds);
            final double endTimeSeconds = Timer.getMonotonicTimestamp() + timeoutSeconds;

            // While endstop is NOT triggered & timout has NOT elapsed
            while (!getEndstop() && (Timer.getMonotonicTimestamp() < endTimeSeconds)) {
                m_hood.setVoltage(Volts.of(-3)); // run the hood backwards until it meets the endstop
                coroutine.yield();
            }
            // Stop the motor
            m_hood.stopMotor();
            // If the endstop is STILL NOT triggered, then the timer ran out.
            if (!getEndstop()) {
                bAlerts.newAlert(String.format("Hood homing timeout (%.2f seconds) overrun; Hood position has not been reset.", timeout.in(Seconds)), Level.HIGH);
                return;
            }
            // Otherwise, the timer did not run out and the hood is homed, reset.
            resetPosition();
        }).whenExited(
            () -> coast()   
        ).named("HoodedShooter.home");
    }

    private final DCMotorSim sim_simModel = new DCMotorSim(
        Models.singleJointedArmFromPhysicalConstants(
            DCMotor.getKrakenX60Foc(1), 0.001, ratio
        ),
        DCMotor.getKrakenX60Foc(1)
    );
    public void simulationInit() {
        var sim_hood = m_hood.getSimState();
        sim_hood.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    }
    public void simulationPeriodic() {
        var sim_hood = m_hood.getSimState();
        sim_hood.setSupplyVoltage(RobotController.getBatteryVoltage());
        
        var sim_hoodMotorVoltage = sim_hood.getMotorVoltageMeasure();
        sim_simModel.setInputVoltage(sim_hoodMotorVoltage.in(Volts));
        sim_simModel.update(0.020); // assume 20 ms loop time

        // apply the new rotor position and velocity to the motor
        sim_hood.setRawRotorPosition(sim_simModel.getAngularPosition());
        sim_hood.setRotorVelocity(sim_simModel.getAngularVelocity());
    }
}
