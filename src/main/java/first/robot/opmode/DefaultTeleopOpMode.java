package first.robot.opmode;

import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.PeriodicOpMode;

import first.robot.Constants;
import first.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.generated.TunerConstants;

import static org.wpilib.units.Units.*;

@Teleop
public class DefaultTeleopOpMode extends PeriodicOpMode {
    private final Robot robot;
    private CommandXboxController primaryJoystick = new CommandXboxController(Constants.Controller.kDriverControllerPort);

    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(Constants.Swerve.kMaxAngularRps).in(RadiansPerSecond); // max angular velocity

    private final SwerveRequest.FieldCentric driveFieldCentric = new SwerveRequest.FieldCentric()
        .withDeadband(MaxSpeed * Constants.Swerve.kDeadbandFraction)
        .withRotationalDeadband(MaxAngularRate * Constants.Swerve.kDeadbandFraction) // Add a 10% deadband
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    

    
    private AngularVelocity kTestVel = RotationsPerSecond.of(10);

    public DefaultTeleopOpMode(Robot robot) {
        this.robot = robot;

        robot.m_drivetrain.setDefaultCommand(robot.m_drivetrain.applyRequest(() ->
            driveFieldCentric.withVelocityX(-primaryJoystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                .withVelocityY(-primaryJoystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                .withRotationalRate(-primaryJoystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
        ));

        // t_enabled
        //     .onTrue(null)
        //     .onFalse(null);
        // robot.kCANUtil.setDefaultCommand(robot.kCANUtil.simulateDisconnectError(primaryJoystick.a()));
        // primaryJoystick.a()
        //     .whileTrue(robot.kCANUtil.simulateDisconnectError(primaryJoystick.a()))
        //     .whileFalse(robot.kCANUtil.simulateDisconnectError(primaryJoystick.a()));
        // primaryJoystick.b()
        //     .whileTrue(robot.kCANUtil.simulateMagenetPositioningError(primaryJoystick.b()))
        //     .whileFalse(robot.kCANUtil.simulateMagenetPositioningError(primaryJoystick.b()));
        
        robot.m_flywheel.setDefaultCommand(robot.m_flywheel.stop());
        primaryJoystick.a()
            .whileTrue(robot.m_flywheel.setMechanismVelocity(() -> kTestVel));
    
        robot.m_hood.setDefaultCommand(robot.m_hood.home(Seconds.of(3)));
        primaryJoystick.b()
            .whileTrue(robot.m_hood.gotoMechanismAngle(() -> Degrees.of(primaryJoystick.getRightTrigger()).times(100)));
    }

    @Override
    public void periodic() {}
}