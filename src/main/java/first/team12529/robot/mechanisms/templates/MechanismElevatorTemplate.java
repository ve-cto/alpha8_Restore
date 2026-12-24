package first.team12529.robot.mechanisms.templates;

import static org.wpilib.units.Units.Centimeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert.Level;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.team12529.robot.util.BetterAlerts;
import first.team12529.robot.util.CANUtil;

public class MechanismElevatorTemplate implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance();
    private final BetterAlerts bAlerts = BetterAlerts.getInstance();
    private final DigitalInput s_homeSwitch;
    private final Debouncer f_homeSwitchDebouncer = new Debouncer(0.015);
    private final Voltage homingVoltage = Volts.of(-1.5);

    private final MotionMagicVoltage c_motionMagicvoltage = new MotionMagicVoltage(0);
    private final CoastOut c_coastOut = new CoastOut();
    private final StaticBrake c_staticBrake = new StaticBrake();

    private final String name;
    private final int numMotors;

    private final TunableDouble tunablekP;
    private final TunableDouble tunablekI;
    private final TunableDouble tunablekD;
    private final TunableDouble tunablekG;
    private final TunableDouble tunablekS;
    private final TunableDouble tunablekV;
    private final TunableDouble tunablekA;
    private final TunableBoolean tunableApplyGains;
    
    private final Mass carriageMass;
    private final Distance drumRadius;
    private final Distance minHeight;
    private final Distance maxHeight;
    private final double gearing;

    private final Angle kRotationsPer1M;
    
    private final ElevatorSim esim;
    
    private Distance distanceSetpoint = Meters.of(0);
    private Angle angleSetpoint = Rotations.of(0);

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration(); // TODO: NOT DO THIS AAHHHHH, at least, not share this configuration between motor objects, see ArmTemplate and copy from that (config in record)

    private record deviceEntry( // TODO: motor config in here
        String name,
        TalonFX device
    ) {}
    private final List<deviceEntry> devices = Collections.synchronizedList(new ArrayList<>());
    
    private record simDeviceEntry(
        TalonFXSimState tfxsim,
        double gearing
    ) {}
    private final List<simDeviceEntry> simDevices = Collections.synchronizedList(new ArrayList<>());

    public MechanismElevatorTemplate(String name, int homeSwitchId, int numMotors, Mass carriageMass, Distance drumRadius, Distance minHeight, Distance maxHeight, double gearing) {
        this.name = name;
        this.numMotors = numMotors;
        this.carriageMass = carriageMass;
        this.drumRadius = drumRadius;
        this.minHeight = minHeight;
        this.maxHeight = maxHeight;
        this.gearing = gearing;
        this.s_homeSwitch = new DigitalInput(homeSwitchId);
        tunablekP = Tunables.addDouble(name + "/kP", 1.0);
        tunablekI = Tunables.addDouble(name + "/kI", 0.0);
        tunablekD = Tunables.addDouble(name + "/kD", 0.0);
        tunablekG = Tunables.addDouble(name + "/kG", 0.0);
        tunablekS = Tunables.addDouble(name + "/kS", 0.0);
        tunablekV = Tunables.addDouble(name + "/kV", 0.0);
        tunablekA = Tunables.addDouble(name + "/kA", 0.0);
        tunableApplyGains = Tunables.addBoolean(name + "/Apply Gains", false);

        // kRotationsPer1M = Rotations.of(gearing / (2*Math.PI*drumRadius.in(Meters))); // use this one if sensorToMechanismRatio is 1 (?)
        kRotationsPer1M = Rotations.of(1 / (2*Math.PI*drumRadius.in(Meters))); 

        if (RobotBase.isSimulation()) {
            DCMotor gearbox = DCMotor.getKrakenX60(numMotors);
            LinearSystem<N2, N1, N2> plant = Models.elevatorFromPhysicalConstants(
                gearbox,
                carriageMass.in(Kilograms),
                drumRadius.in(Meters),
                gearing
            );
            this.esim = new ElevatorSim(plant, gearbox, minHeight.in(Meters), maxHeight.in(Meters), true, minHeight.in(Meters));
        } else {
            this.esim = null;
        }
    }

    /**
     * Publish statistics to NetworkTables. 
     * Required to run periodically as debouncing and averaging logic is included in this loop.
     */
    public void telemetrize() {
        f_homeSwitchDebouncer.calculate(getRawHomeSwitch());
        if (tunableApplyGains.getAsBoolean()) {
            tunableApplyGains.set(false);
            setGains(tunablekP.get(), tunablekI.get(), tunablekD.get(), tunablekG.get(), tunablekS.get(), tunablekV.get(), tunablekA.get());
        }

        Telemetry.log(name + "/isAtSetpoint", _isAtSetpoint(Centimeters.of(5)));
        Telemetry.log(name + "/getHomeSwitch", getHomeSwitch());
        Telemetry.log(name + "/setpoint/distanceMeters", getDistanceSetpoint().in(Meters));
        Telemetry.log(name + "/setpoint/angleRotations", getAngleSetpoint().in(Rotations));
        Telemetry.log(name + "/MotionMagic/cruiseVelocity", motorConfig.MotionMagic.MotionMagicCruiseVelocity);
        Telemetry.log(name + "/MotionMagic/acceleration", motorConfig.MotionMagic.MotionMagicAcceleration);
        Telemetry.log(name + "/MotionMagic/jerk", motorConfig.MotionMagic.MotionMagicJerk);

        for (deviceEntry entry : devices) {
            Telemetry.log(name + "/Motors/" + entry.name + "/rotorVelocity", entry.device.getVelocity().getValue().in(RotationsPerSecond));
            Telemetry.log(name + "/Motors/" + entry.name + "/rotorPosition", entry.device.getPosition().getValue().in(Rotations));
            Telemetry.log(name + "/Motors/" + entry.name + "/motorVoltage", entry.device.getMotorVoltage().getValue().in(Volts));
            Telemetry.log(name + "/Motors/" + entry.name + "/motorThrottle", entry.device.getThrottle());
            Telemetry.log(name + "/Motors/" + entry.name + "/isRunning", entry.device.getThrottle() != 0);
            Telemetry.log(name + "/Motors/" + entry.name + "/MotionMagic/isRunning", entry.device.getMotionMagicIsRunning().getValue());
            Telemetry.log(name + "/Motors/" + entry.name + "/MotionMagic/activeTrajectoryPosition", Rotations.of(entry.device.getClosedLoopReference().getValue()));
            Telemetry.log(name + "/Motors/" + entry.name + "/MotionMagic/activeTrajectoryVelocity", RotationsPerSecond.of(entry.device.getClosedLoopReferenceSlope().getValue()));
        }
    }
    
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
        FeedbackConfigs fconfig = new FeedbackConfigs().withSensorToMechanismRatio(this.gearing).withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor);
        this.motorConfig = this.motorConfig.withFeedback(fconfig).withMotorOutput(mconfig);
        device.getConfigurator().apply(this.motorConfig);
        deviceEntry entry = new deviceEntry(name, device);

        devices.add(entry);
        kCANUtil.registerDevice(name, deviceId, bus, CANUtil.DeviceType.TalonFX, devices.get(id).device);
        if (!RobotBase.isReal()) {
            TalonFXSimState tfxsim = device.getSimState();
            simDeviceEntry sEntry = new simDeviceEntry(tfxsim, gearing);
            simDevices.add(sEntry);
        }
        return id;
    }

    /**
     * Configure the PID+ gains of the devices in this mechanism.
     * @implNote All devices in this mechanism are configured with this method.
     * @param kP
     * @param kI
     * @param kD
     * @param kG
     * @param kS
     * @param kV
     * @param kA
     */
    public void setGains(double kP, double kI, double kD, double kG, double kS, double kV, double kA) {
        Slot0Configs gains = new Slot0Configs()
            .withKP(kP)
            .withKI(kI)
            .withKD(kD)
            .withKG(kG)
            .withKS(kS)
            .withKV(kV)
            .withKA(kA)
            .withGravityType(GravityTypeValue.Elevator_Static);

        applyConfig(motorConfig.withSlot0(gains));
    }

    /**
     * Command a height setpoint of the mechanism relative to the mechanism's homed position using MotionMagic.
     * @param height Height setpoint relative to home.
     */
    private void _goToHeight(Distance height) {
        Angle targetRotations = Rotations.of(height.in(Meters) * kRotationsPer1M.in(Rotations));
        distanceSetpoint = height;
        angleSetpoint = targetRotations;
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device.setControl(c_motionMagicvoltage.withPosition(targetRotations));
            }
        }
    }

    /**
     * Override the mechanism's angle setpoint with a new value.
     * @param angle New setpoint
     */
    private void overrideSetpoint(Distance height) {
        Angle targetRotations = Rotations.of(height.in(Meters) * kRotationsPer1M.in(Rotations));
        distanceSetpoint = height;
        angleSetpoint = targetRotations;
    }

    /**
     * Command a height setpoint of the mechanism relative to its' homed position.
     * @param height Height setpoint.
     * @return Repeating command.
     */
    public Command goToHeight(Distance height) {
        return run(coroutine -> {
            overrideSetpoint(height);
            // bAlerts.newAlert("Setpoint overwritten!!");
            while (true) {
            // while (!isAtSetpoint(Centimeters.of(10)).getAsBoolean()) {
                // bAlerts.newAlert("Entered while loop!");
                _goToHeight(height);
                coroutine.yield();
            }
        }).named(name + ".goToHeight");
    }

    /**
     * Command the mechanism to home and reset its position.
     * @implNote This command assumes a limit switch is located at the mechanism's minimum height, defined in this class's constructor.
     * @implNote If this command is called and the mechanism begins homing, and the limit switch is triggered by some other object that is not connected to the mechanism, homing will terminate and create an Alert.
     * @return Command that ends when either successfully homed, timed out, or with a false home.
     */
    public Command home() {
        return run(coroutine -> {
            if (RobotBase.isReal()) {
                Timer timeout = Timer.createStarted();
                
                while (!(getRawHomeSwitch() || timeout.hasElapsed(3))) {
                    synchronized (devices) {
                        for (deviceEntry entry : devices) {
                            entry.device.setVoltage(homingVoltage);
                        }
                    }  
                    coroutine.yield();
                }
                synchronized (devices) {
                        for (deviceEntry entry : devices) {
                            entry.device.setControl(c_staticBrake);
                        }
                    }
                coroutine.wait(Milliseconds.of(100));
                if (getHomeSwitch()) {
                    resetPosition();
                } else {
                    if (timeout.hasElapsed(3)) {
                        bAlerts.newAlert("MechanismElevatorTemplate object '" + name + "' attempted homing but could not complete, due to the timeout being elapsed.", Level.HIGH, name + "Alerts");
                        return;
                    }
                    if (!getHomeSwitch()) {
                        bAlerts.newAlert("MechanismElevatorTemplate object '" + name + "' attempted homing but could not complete, due to the switch being accidentally triggered during homing.", Level.HIGH, name + "Alerts");
                        return;
                    }
                    resetPosition(); // if we get here, then the timeout has NOT elapsed, but the switch IS pressed, therefor gravity or momentum PROBABLY brought the elevator down to the switch.
                    bAlerts.newAlert("MechanismElevatorTemplate object '" + name + "' attempted homing and succeeded, however with unusual complications. Consult the programmer for more information.", Level.MEDIUM, name + "Alerts");
                    return;
                }
            } else { // simulation
                overrideSetpoint(Meters.of(0));
                resetPosition();
                
            }
        }).named(name + ".home");
    }

    /**
     * Command the mechanism to StaticBrake, naturally counteracting movement.
     * Note that this may not guarantee no movement.
     * @return Repeating command.
     */
    public Command staticBrake() {
        return run(coroutine -> {
            synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device.setControl(c_staticBrake);
            }
        }
        }).named(name + ".staticBrake");
    }

    /**
     * Command the mechanism to CoastOut, removing all power and restrictions to the motors.
     * @return Repeating command.
     */
    public Command coast() {
        return run(coroutine -> {
            synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device.setControl(c_coastOut);
            }
        }
        }).named(name + ".coast");
    }

    /**
     * Reset the mechanism's position to its minimum height defined in this class's constructor.
     * This is a blocking method as it configures TalonFX objects.
     */
    private void resetPosition() {
        synchronized (devices) {
            if (RobotBase.isSimulation()) {
                esim.setState(0, 0);
            }
            for (deviceEntry entry : devices) {
                entry.device.setPosition(0);
            }
        }
    }
    
    /**
     * Get whether the mechanism's homing switch is triggered.
     * @return True if the switch is triggered.
     */
    private boolean getRawHomeSwitch() {
        return s_homeSwitch.get();
    }
    /**
     * Get whether the mechanism's homing switch is triggered after debouncing.
     * @return True if the debounced switch is triggered.
     */
    public boolean getHomeSwitch() {
        return f_homeSwitchDebouncer.calculate(getRawHomeSwitch());
    }

    /**
     * Get the mechanism's height setpoint.
     * @return Distance of the mechanism's setpoint relative to its' homed position.
     */
    public Distance getDistanceSetpoint() {
        return distanceSetpoint;
    }
    /**
     * Get the mechanism's setpoint in motor rotations.
     * @return Angle of the mechanism's setpoint in motor rotations.
     */
    public Angle getAngleSetpoint() {
        return angleSetpoint;
    }

    /**
     * Get whether the mechanism's current position is within a tolerance of the mechanism's setpoint.
     * @param tolerance Angle tolerance in both the positive and negative direction.
     * @return Boolean object of whether the mechanism's angle is within tolerance.
     */
    private boolean _isAtSetpoint(Angle tolerance) {
        Angle t = Rotations.of(0);
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                t = t.plus(entry.device.getPosition().getValue());
            }
        }
        t = t.div(numMotors);

        return t.isNear(getAngleSetpoint(), tolerance);
    }

    /**
     * Get whether the mechanism's current position is within a tolerance of the mechanism's setpoint.
     * @param tolerance Angle tolerance in both the positive and negative direction.
     * @return Trigger object of whether the mechanism's angle is within tolerance.
     */
    public Trigger isAtSetpoint(Angle tolerance) {
        return new Trigger(() -> _isAtSetpoint(tolerance));
    }

    /**
     * Get whether the mechanism's current position is within a tolerance of the mechanism's setpoint.
     * @param tolerance Distance tolerance in both the positive and negative direction.
     * @return Boolean object of whether the mechanism's height is within tolerance.
     */
    private boolean _isAtSetpoint(Distance tolerance) {
        // Distance t = Meters.of(0);
        // synchronized (devices) {
        //     for (deviceEntry entry : devices) {
        //         t = t.plus(Meters.of(entry.device.getPosition().getValue().in(Rotations) * kRotationsPer1M.in(Rotations)));
        //     }
        // }
        // t = t.div(numMotors);
        // t = Meters.of(devices.get(0).device.getPosition().getValue().in(Rotations));
        // System.out.print(t.toLongString());
        // System.out.println(t.isNear(getDistanceSetpoint(), tolerance));
        Distance position = Meters.of(devices.get(0).device.getPosition().getValue().in(Rotations) * 2.0 * Math.PI * drumRadius.in(Meters));

        return position.isNear(getDistanceSetpoint(), tolerance);
    }

    /**
     * Get whether the mechanism's current position is within a tolerance of the mechanism's setpoint.
     * @param tolerance Distance tolerance in both the positive and negative direction.
     * @return Trigger object of whether the mechanism's height is within tolerance.
     */
    public Trigger isAtSetpoint(Distance tolerance) {
        return new Trigger(() -> _isAtSetpoint(tolerance));
    }

    /**
     * Configure the MotionMagic constants of the devices in this mechanism.
     * @param cruise MotionMagic cruise velocity target. (rps)
     * @param acceleration MotionMagic acceleration target. (rps^2)
     * @param jerk MotionMagic jerk target. (rps^3)
     */
    public void setMotionMagic(double cruise, double acceleration, double jerk) {
        MotionMagicConfigs mm = motorConfig.MotionMagic;
        mm.MotionMagicAcceleration = acceleration;
        mm.MotionMagicCruiseVelocity = cruise;
        // mm.MotionMagicExpo_kA;
        // mm.MotionMagicExpo_kV;
        mm.MotionMagicJerk = jerk;
        applyConfig(motorConfig);
    }

    //TODO: copy how this is handled in MechanismArmTemplate (using consumers)
    //TODO: make sure this doesn't override stuff like motor inversion
    /**
     * Apply a TalonFXConfiguration to all devices in this mechanism.
     * @param update 
     */
    public void applyConfig(TalonFXConfiguration config) {
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device.getConfigurator().apply(config);
            }
        }
    }

    public void simulationPeriodic() {
        esim.setInputVoltage(simDevices.get(0).tfxsim.getMotorVoltage());
        esim.update(0.020);
        for (simDeviceEntry sEntry : simDevices) {
            sEntry.tfxsim.setSupplyVoltage(RobotController.getBatteryVoltage());
            double circumference = 2.0 * Math.PI * drumRadius.in(Meters);
            double rotorRotations = (esim.getPosition() / circumference) * sEntry.gearing;
            double rotorRps = (esim.getVelocity() / circumference) * sEntry.gearing;

            sEntry.tfxsim.setRawRotorPosition(rotorRotations);
            sEntry.tfxsim.setRotorVelocity(rotorRps);
        }
    }
}
