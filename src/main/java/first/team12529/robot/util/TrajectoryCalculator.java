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

package first.team12529.robot.util;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import static org.wpilib.units.Units.Degree;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meter;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RotationsPerMinute;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.TimeUnit;


import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.Measure;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;


public class TrajectoryCalculator {
    private InterpolatingMeasureTreeMap<DistanceUnit, AngularVelocityUnit> shooterSpeedTreeMapPL = new InterpolatingMeasureTreeMap<DistanceUnit, AngularVelocityUnit>();
    private InterpolatingMeasureTreeMap<DistanceUnit, AngleUnit> hoodAngleTreeMapPL = new InterpolatingMeasureTreeMap<DistanceUnit, AngleUnit>();
    private InterpolatingMeasureTreeMap<DistanceUnit, TimeUnit> ballAirtimeTreeMapPL = new InterpolatingMeasureTreeMap<DistanceUnit, TimeUnit>();

    public TrajectoryCalculator() {
        shooterSpeedTreeMapPL.put(Meters.of(0.9), RotationsPerMinute.of(2700));
        shooterSpeedTreeMapPL.put(Meters.of(1.9), RotationsPerMinute.of(2800));
        shooterSpeedTreeMapPL.put(Meters.of(2.9), RotationsPerMinute.of(3300));
        shooterSpeedTreeMapPL.put(Meters.of(3.25), RotationsPerMinute.of(3390));
        shooterSpeedTreeMapPL.put(Meters.of(4), RotationsPerMinute.of(3625));
        shooterSpeedTreeMapPL.put(Meters.of(5.3), RotationsPerMinute.of(3950));
        shooterSpeedTreeMapPL.put(Meters.of(7), RotationsPerMinute.of(3950));

        hoodAngleTreeMapPL.put(Meters.of(0.9), Degrees.of(70));
        hoodAngleTreeMapPL.put(Meters.of(1.9), Degrees.of(65));
        hoodAngleTreeMapPL.put(Meters.of(2.9), Degrees.of(62));
        hoodAngleTreeMapPL.put(Meters.of(3.25), Degrees.of(60));
        hoodAngleTreeMapPL.put(Meters.of(4), Degrees.of(59));
        hoodAngleTreeMapPL.put(Meters.of(5.3), Degrees.of(57));
        hoodAngleTreeMapPL.put(Meters.of(7), Degrees.of(57));

        ballAirtimeTreeMapPL.put(Meters.of(0.9), Seconds.of(0.89));
        ballAirtimeTreeMapPL.put(Meters.of(1.9), Seconds.of(1));
        ballAirtimeTreeMapPL.put(Meters.of(2.9), Seconds.of(1.2));
        ballAirtimeTreeMapPL.put(Meters.of(4), Seconds.of(1.3));
        ballAirtimeTreeMapPL.put(Meters.of(5.3), Seconds.of(1.5));
        ballAirtimeTreeMapPL.put(Meters.of(7), Seconds.of(1.5));
    }

    public void periodic() {}
    
    /**
     * Get the Pose2d of imaginary shooting target, which adjusts based on robot velocity & gamepiece airtime.
     * @param state Copy of {@link frc.robot.subsystems.CommandSwerveDrivetrain} drive state
     * @param target Pose2d of real shooting target
     * @return Pose2d of new shooting target
     */
    public Translation2d getVirTarget(SwerveDriveState state, Translation2d target) {
        Pose2d pose = state.Pose;

        Distance realDistanceLength = Meters.of(target.minus(pose.getTranslation()).getNorm());
        
        Angle robotRotation = Radians.of(pose.getRotation().getRadians());

        LinearVelocity velXField = MetersPerSecond.of(Math.cos(robotRotation.in(Radians)) * state.Velocity.vx - Math.sin(robotRotation.in(Radians)) * state.Velocity.vy);

        LinearVelocity velYField = MetersPerSecond.of(Math.sin(robotRotation.in(Radians)) * state.Velocity.vx + Math.cos(robotRotation.in(Radians)) * state.Velocity.vy);
        velYField = velYField.times(-1);
        velXField = velXField.times(-1);

        
        Translation2d robotVel = new Translation2d(velXField.in(MetersPerSecond), velYField.in(MetersPerSecond));
        Time airtime = Seconds.of(ballAirtimeTreeMapPL.get(realDistanceLength).in(Seconds));
        
        Translation2d targetCompensationOffset = robotVel.times(airtime.in(Seconds));
        Translation2d compensatedTargetLocation = target.plus(targetCompensationOffset);
        return (realDistanceLength.in(Meters) > 1) ? compensatedTargetLocation : target;
    }

    public record ShotSolution(
        Angle hoodAngle,
        AngularVelocity shooterSpeed,
        Translation2d virtualTarget
    ) {}

    /**
     * Get the required position and velocity targets for the hood and shooter for a given target.
     * @param state Copy of {@link first.robot.subsystems.CommandSwerveDrivetrain} drive state
     * @param target Pose2d of real shooting target
     * @return Object[] of required hood angle degrees, shooter speed RPM, and virtual target location. 
     */
    public ShotSolution getHoodShooter(SwerveDriveState state, Translation2d target) {
        Translation2d virtualTarget = getVirTarget(state, target);
        
        Distance compensatedDistance = Meters.of(virtualTarget.minus(state.Pose.getTranslation()).getNorm());

        return new ShotSolution(Degrees.of(hoodAngleTreeMapPL.get(compensatedDistance).in(Degrees)), RotationsPerSecond.of(shooterSpeedTreeMapPL.get(compensatedDistance).in(RotationsPerSecond)), virtualTarget);
    }
}
