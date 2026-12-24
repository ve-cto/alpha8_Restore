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

package first.team12529.robot.mechanisms.templates;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.team12529.robot.util.BetterAlerts;
import first.team12529.robot.util.CANUtil;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert.Level;

public class MechanismFlywheelTemplate implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance();
    private final BetterAlerts bAlerts = BetterAlerts.getInstance();

    private final VelocityVoltage c_velocityVoltage = new VelocityVoltage(0).withSlot(0);
    private final CoastOut c_coastOut = new CoastOut();

    private AngularVelocity mechanismVelocitySetpoint = RotationsPerSecond.of(0);

    private LinearFilter mechanismVelocityFilter = LinearFilter.movingAverage(5);
    private AngularVelocity mechanismVelocityFilteredValue = RotationsPerSecond.of(0);

    private final String name;
    private final double ratio;
    private final double inertia;
    private final int numMotors;

    private final TunableDouble tunablekP;
    private final TunableDouble tunablekI;
    private final TunableDouble tunablekD;
    private final TunableDouble tunablekS;
    private final TunableDouble tunablekV;
    private final TunableBoolean tunableApplyGains;

    
    public MechanismFlywheelTemplate(String name, int numMotors, double ratio, double J) {
        this.name = name;
        this.numMotors = numMotors;
        this.ratio = ratio;
        this.inertia = J;
        tunablekP = Tunables.addDouble(name + "/kP", 1.0);
        tunablekI = Tunables.addDouble(name + "/kI", 0.0);
        tunablekD = Tunables.addDouble(name + "/kD", 0.0);
        tunablekS = Tunables.addDouble(name + "/kS", 0.0);
        tunablekV = Tunables.addDouble(name + "/kV", 0.0);
        tunableApplyGains = Tunables.addBoolean(name + "/Apply Gains", false);
    }

    private record deviceEntry( //TODO: device config in here like MechanismArmTemplate
        String name,
        TalonFX device,
        double ratio
    ) {}
    private final List<deviceEntry> devices = Collections.synchronizedList(new ArrayList<>());
    
    private record simDeviceEntry(
        FlywheelSim fwsim,
        TalonFXSimState tfxsim,
        double ratio
    ) {}
    private final List<simDeviceEntry> simDevices = Collections.synchronizedList(new ArrayList<>());
    
    /**
     * Get whether a device of a given (local) ID exists within this Mechanism.
     * @param id ID to check
     * @return True if device exists
     */
    private boolean exists(int id) {
        return id >= 0 && id < devices.size();
    }

    /**
     * Create a new TalonFX object into this Mechanism with given information.
     * @param name Readable device name 
     * @param deviceId CAN ID of device on local bus
     * @param bus CANBus object that device is present on
     * @param invert InvertedValue of the rotational invert of the device
     * @return
     */
    public int addDevice(String name, int deviceId, CANBus bus, InvertedValue invert) {
        int id = devices.size();
        TalonFX device = new TalonFX(deviceId, bus);
        MotorOutputConfigs mconfig = new MotorOutputConfigs().withInverted(invert);
        FeedbackConfigs fconfig = new FeedbackConfigs().withSensorToMechanismRatio(ratio).withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor);
        TalonFXConfiguration config = new TalonFXConfiguration().withMotorOutput(mconfig).withFeedback(fconfig); // <-----
        device.getConfigurator().apply(config);
        deviceEntry entry = new deviceEntry(name, device, ratio);
        devices.add(entry);
        if (RobotBase.isSimulation()) {
            simDeviceEntry sEntry = new simDeviceEntry(
                new FlywheelSim(Models.flywheelFromPhysicalConstants(DCMotor.getKrakenX60(1), this.inertia, ratio), 
                DCMotor.getKrakenX60(1)), device.getSimState(),
                ratio
            );
            simDevices.add(sEntry);
        }
        kCANUtil.registerDevice(name, deviceId, bus, CANUtil.DeviceType.TalonFX, devices.get(id).device);
        return id;
    }

    /**
     * Command a voltage output of all motors in this mechanism.
     * @param volt Voltage output.
     */
    public void setAllVoltage(Voltage volt) {
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device.setVoltage(volt);
            }
        }
    }

    /**
     * Command a voltage output of all motors in this mechanism.
     * @param volt Voltage output as a supplier.
     */
    public Command setAllVoltage(Supplier<Voltage> volt) {
        return run(coroutine -> {
            setAllVoltage(volt.get());
        }).named(String.format("%s.setAllVoltage", name));
    }

    /**
     * Command a throttle output of all motors in this mechanism.
     * @param throttle Throttle output in the range of -1 to 1.
     */
    public void setAllThrottle(double throttle) {
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device.setThrottle(throttle);
            }
        }
    }

    /**
     * Command a throttle output of all motors in this mechanism.
     * @param throttle Throttle output in the range of -1 to 1 as a DoubleSupplier.
     */
    public Command setAllThrottle(DoubleSupplier throttle) {
        return run(coroutine -> {
            setAllThrottle(throttle.getAsDouble());
        }).named(String.format("%s.setAllThrottle", name));
    }

    /**
     * Configure the PID+ gains of a specific device in this mechanism.
     * @param id Local ID of device to configure.
     * @param kP
     * @param kI
     * @param kD
     * @param kS
     * @param kV
     * @return
     */
    public StatusCode setGains(int id, double kP, double kI, double kD, double kS, double kV) {
        return applySlot0Configs(id, new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKV(kV).withKS(kS));
    }
    
    /**
     * Configure the PID+ gains of the devices in this mechanism.
     * @implNote All devices in this mechanism are configured with this method.
     * @param kP
     * @param kI
     * @param kD
     * @param kS
     * @param kV
     */
    public void setGains(double kP, double kI, double kD, double kS, double kV) {
        Slot0Configs config = new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKV(kV).withKS(kS);
        for (int i = 0; i < devices.size(); i++) {
            applySlot0Configs(i, config);
        }
    }

    /**
     * Command a velocity setpoint of the mechanism relative to 0, where +ve is clockwise.
     * @param velocity Velocity setpoint relative to 0.
     * @return Repeating command.
     */
    public Command setMechanismVelocity(Supplier<AngularVelocity> velocity) {
        return run(coroutine -> {
            while (true) {
                _setMechanismVelocity(velocity.get());
                // bAlerts.setAlertContents(alertMechanismVelocityId, velocity.get().toLongString());
                coroutine.yield();
            }
        }).named(String.format("%s.setMechanismVelocity", name));
    }

    /**
     * Command the mechanism to CoastOut, removing all power and restrictions to the motors.
     * @return Repeating command.
     */
    public Command coast() {
        return run(coroutine -> {
            mechanismVelocitySetpoint = RotationsPerSecond.of(0);
            while (true) {
                synchronized (devices) {
                    for (deviceEntry device : devices) {
                        device.device.setControl(c_coastOut);
                    }
                }
            }
        }).named("SimpleFlywheel.stop");
    }

    //TODO: make more like MechanismArmTemplate with consumers
    private StatusCode applySlot0Configs(int id, Slot0Configs config) {
        StatusCode status = devices.get(id).device.getConfigurator().apply(config);
        if (!status.isOK()) {
            bAlerts.newAlert(
                String.format("Device '%s' (ID %s, CANBus %s) has reported abnormal StatusCode %s during configuration. Timestamp: %s", devices.get(id).name, devices.get(id).device.getDeviceID(), devices.get(id).device.getNetwork().toString(), status.name(), Timer.getMonotonicTimestamp()), 
                Level.HIGH, 
                "CANAlerts");
        }
        return status;
    }

    // public AngularVelocity getMotorVelocity(int id) {
    //     return devices.get(id).device.getVelocity().getValue();
    // }

    //TODO: average output across all the motors
    /**
     * Get the unfiltered velocity of the mechanism.
     * @return AngularVelocity of unfiltered mechanism velocity.
     */
    public AngularVelocity getUnfilteredMechanismVelocity() {
        // if (exists(0)) return devices.get(0).device.getVelocity().getValue().div(devices.get(0).ratio);
        if (exists(0)) return devices.get(0).device.getVelocity().getValue();
        return RotationsPerSecond.of(0);
    }

    /**
     * Get the filtered velocity of the mechanism.
     * @return AngularVelocity of the filtered mechanism velocity.
     */
    public AngularVelocity getMechanismVelocity() {
        return mechanismVelocityFilteredValue;
    }

    /**
     * Get the velocity setpoint of the mechanism.
     * @return AngularVelocity of the mechanism's setpoint.
     */
    public AngularVelocity getVelocitySetpoint() {
        return mechanismVelocitySetpoint;
    }

    /**
     * Get whether the mechanism's current position is within a tolerance of the mechanism's setpoint.
     * @param tolerance Angle tolerance in both the positive and negative direction.
     * @return Boolean object of whether the mechanism's angle is within tolerance.
     */
    public Trigger isAtSetpoint(AngularVelocity tolerance) {
        return new Trigger(() -> getMechanismVelocity().isNear(getVelocitySetpoint(), tolerance));
    }

    public boolean _isAtSetpoint(AngularVelocity tolerance) {
        AngularVelocity t = RotationsPerSecond.of(0);
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                t = t.plus(entry.device.getVelocity().getValue());
            }
        }
        t = t.div(numMotors); //TODO: add in constructor

        return t.isNear(getVelocitySetpoint(), tolerance);
    }

    /**
     * Publish statistics to NetworkTables. 
     * Required to run periodically as debouncing and averaging logic is included in this loop.
     */
    public void telemetrize() {
        mechanismVelocityFilteredValue = RotationsPerSecond.of(mechanismVelocityFilter.calculate(getUnfilteredMechanismVelocity().in(RotationsPerSecond)));
        
        if (tunableApplyGains.getAsBoolean()) {
            tunableApplyGains.set(false);
            setGains(tunablekP.get(), tunablekI.get(), tunablekD.get(), tunablekS.get(), tunablekV.get());
        }
        
        Telemetry.log(String.format("%s/mechanismVelocityFiltered", name), mechanismVelocityFilteredValue.in(RotationsPerSecond));
        Telemetry.log(String.format("%s/mechanismVelocitySetpoint", name), mechanismVelocitySetpoint.in(RotationsPerSecond));
        Telemetry.log(String.format("%s/mechanismVelocityUnfiltered", name), getUnfilteredMechanismVelocity().in(RotationsPerSecond));
        Telemetry.log(String.format("%s/atSetpoint", name), mechanismVelocityFilteredValue.isNear(mechanismVelocitySetpoint, RotationsPerSecond.of(5)));
        

        for (deviceEntry entry : devices) {
            Telemetry.log(name + "/Motors/" + entry.name + "/rotorVelocity", entry.device.getVelocity().getValue().times(ratio).in(RotationsPerSecond));
            Telemetry.log(name + "/Motors/" + entry.name + "/rotorPosition", entry.device.getPosition().getValue().times(ratio).in(Rotations));
            Telemetry.log(name + "/Motors/" + entry.name + "/motorVoltage", entry.device.getMotorVoltage().getValue().in(Volts));
            Telemetry.log(name + "/Motors/" + entry.name + "/motorThrottle", entry.device.getThrottle());
            Telemetry.log(name + "/Motors/" + entry.name + "/isRunning", entry.device.getThrottle() != 0);
        }
    }

    /**
     * Command a velocity setpoint of the mechanism relative to 0, where +ive is clockwise.
     * @param vel Velocity setpoint relative to 0.
     */
    private void _setMechanismVelocity(AngularVelocity vel) {
        mechanismVelocitySetpoint = vel;
        synchronized (devices) {
            for (deviceEntry device : devices) {
                device.device.setControl(c_velocityVoltage.withVelocity(vel));
            }
        }
    }

    public void simulationPeriodic() {
        if (!RobotBase.isSimulation()) return;
        synchronized (simDevices) {
            for (simDeviceEntry simDevice : simDevices) {
                simDevice.tfxsim.setSupplyVoltage(RobotController.getBatteryVoltage());
                simDevice.fwsim.setInputVoltage(simDevice.tfxsim.getMotorVoltage());
                simDevice.fwsim.update(0.02);

                AngularVelocity mechanismRps = RadiansPerSecond.of(simDevice.fwsim.getAngularVelocity());
                AngularVelocity rotorRps = mechanismRps.times(simDevice.ratio);
                simDevice.tfxsim.setRotorVelocity(rotorRps);
            }
        }
    }
}
