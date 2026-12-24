package first.team12529.robot.opmode;

import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;

import first.team12529.robot.Constants;
import first.team12529.robot.Robot;
import first.team12529.robot.commands.ShootAtTarget;
import first.team12529.robot.generated.TunerConstants;
import first.team12529.robot.util.BetterAlerts;

import com.ctre.phoenix6.swerve.SwerveRequest;

import static org.wpilib.units.Units.*;

@Teleop
public class DefaultTeleopOpMode extends PeriodicOpMode {
    private final Robot robot;
    private BetterAlerts bAlerts = BetterAlerts.getInstance();
    private CommandXboxController primaryJoystick = new CommandXboxController(Constants.Controller.kDriverControllerPort);

    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(Constants.Swerve.kMaxAngularRps).in(RadiansPerSecond); // max angular velocity

    private ShootAtTarget shootAtTarget;
    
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

        robot.m_shooter.setDefaultCommand(robot.m_shooter.coast());
        robot.m_hood.setDefaultCommand(robot.m_hood.home(Seconds.of(3)));
        robot.m_intake.setDefaultCommand(robot.m_intake.coast());
        robot.m_stopper.setDefaultCommand(robot.m_stopper.extend());
        robot.m_feeder.setDefaultCommand(robot.m_feeder.coast());

        shootAtTarget = new ShootAtTarget(
            robot,
            () -> robot.fieldMap.getHubPose().getTranslation(),
            () -> -primaryJoystick.getLeftY() * MaxSpeed,
            () -> -primaryJoystick.getLeftX() * MaxSpeed
        );

        // robot.m_elevator.setDefaultCommand(robot.m_elevator.staticBrake());
        // primaryJoystick.b().whileTrue(
            // robot.m_elevator.goToHeight(Meters.of(1))
        // );
        // primaryJoystick.x().whileTrue(
            // robot.m_elevator.home()  
        // );

        // primaryJoystick.a().whileTrue(shootAtTarget);
        primaryJoystick.a().whileTrue(robot.m_arm.goToAngle(() -> Degrees.of(30)));
        primaryJoystick.b().whileTrue(robot.m_arm.goToAngle(() -> Degrees.of(-30)));

        primaryJoystick.x().whileTrue(
            robot.m_arm.goToAngle(() -> Degrees.of((primaryJoystick.getRightTrigger() * 90) - 45))
        );

        robot.m_arm.setDefaultCommand(robot.m_arm.staticBrake());
    }

    @Override
    public void periodic() {}
}