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

package first.robot.util;

import java.util.ArrayList;
import java.util.Collection;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

public class TrajectoryCalculator implements Mechanism {
    private final Pose2d blueHubPose = new Pose2d(4.65, 4, new Rotation2d());
    private final Pose2d redHubPose = new Pose2d(12, 4, new Rotation2d());

    private final Pose2d blueFuelHigh = new Pose2d(new Translation2d(1, 6), new Rotation2d());
    private final Pose2d blueFuelLow = new Pose2d(new Translation2d(1, 2), new Rotation2d());
    private final Pose2d redFuelHigh = new Pose2d(new Translation2d(15, 6), new Rotation2d());
    private final Pose2d redFuelLow = new Pose2d(new Translation2d(15, 2), new Rotation2d());

    private Collection<Pose2d> redPoses = new ArrayList<>(); 
    private Collection<Pose2d> bluePoses = new ArrayList<>(); 

    private boolean isRedAlliance = true;

    private double shooterSpeedPairs[][] = {
        {0.9, 2700},
        {1.9, 2800},
        {2.9, 3300},
        {3.25, 3390},
        {4, 3625},
        {5.3, 3950},
        {7, 3950} // hold
    };

    private double hoodAnglePairsDegrees[][] = {
        {0.9, 70},
        {1.9, 65},
        {2.9, 62},
        {3.25, 60},
        {4, 59},
        {5.3, 57},
        {7, 57} // hold
    };

    private double ballAirtimePairs[][] = { // seconds
        {0.9, 0.89},
        {1.9, 1},
        {2.9, 1.2},
        {4, 1.3},
        {5.3, 1.5},
        {7, 1.5} // hold
    };

    private InterpolatingDoubleTreeMap shooterSpeedTreeMap = new InterpolatingDoubleTreeMap();
    private InterpolatingDoubleTreeMap hoodAngleTreeMap = new InterpolatingDoubleTreeMap();
    private InterpolatingDoubleTreeMap ballAirtimeTreeMap = new InterpolatingDoubleTreeMap();

    public TrajectoryCalculator() {
        updateAlliance();
        for (int i = 0; i < shooterSpeedPairs.length; i++) {
            shooterSpeedTreeMap.put(shooterSpeedPairs[i][0], shooterSpeedPairs[i][1]);
        }

        for (int i = 0; i < hoodAnglePairsDegrees.length; i++) {
            hoodAngleTreeMap.put(hoodAnglePairsDegrees[i][0], hoodAnglePairsDegrees[i][1]);
        }

        for (int i = 0; i < ballAirtimePairs.length; i++) {
            ballAirtimeTreeMap.put(ballAirtimePairs[i][0], ballAirtimePairs[i][1]);
        }

        this.redPoses.add(redFuelHigh);
        this.redPoses.add(redFuelLow);
        this.bluePoses.add(blueFuelHigh);
        this.bluePoses.add(blueFuelLow);
    }

    public void periodic() {}

    /**
     * Get the closest shooting target for alliance fuel.
     * @param state Copy of {@link frc.robot.subsystems.CommandSwerveDrivetrain} drive state
     * @return Closest shooting target as a Pose2d supplier
     */
    public Supplier<Pose2d> getClosestAllianceFuel(Supplier<SwerveDriveState> state) {
        return () -> {
            Pose2d nearest = this.isRedAlliance ? state.get().Pose.nearest(redPoses) : state.get().Pose.nearest(bluePoses);
            return nearest;
        };
    }
    
    /**
     * Get the Pose2d of imaginary shooting target, which adjusts based on robot velocity.
     * @param state Copy of {@link frc.robot.subsystems.CommandSwerveDrivetrain} drive state
     * @param target Pose2d of real shooting target
     * @return Pose2d of new shooting target
     */
    public Translation2d getVirTarget(SwerveDriveState state, Pose2d target) {
        Pose2d pose = state.Pose;

        double realDistanceLength = target.getTranslation().minus(pose.getTranslation()).getNorm();
        double robotRotation = pose.getRotation().getRadians();
        double velXField = Math.cos(robotRotation) * state.Velocity.vx - Math.sin(robotRotation) * state.Velocity.vy;

        double velYField = Math.sin(robotRotation) * state.Velocity.vx + Math.cos(robotRotation) * state.Velocity.vy;
        velYField = -velYField;
        velXField = -velXField;

        Translation2d robotVel = new Translation2d(velXField, velYField);
        double airtime = ballAirtimeTreeMap.get(realDistanceLength);
        
        Translation2d targetCompensationOffset = robotVel.times(airtime);
        Translation2d compensatedTargetLocation = target.getTranslation().plus(targetCompensationOffset);
        return (realDistanceLength > 1) ? compensatedTargetLocation : target.getTranslation();
    }

    /**
     * Get the required position and velocity targets for the hood and shooter for a given target.
     * @param state Copy of {@link first.robot.subsystems.CommandSwerveDrivetrain} drive state
     * @param target Pose2d of real shooting target
     * @return Object[] of required hood angle degrees, shooter speed RPM, and virtual target location. 
     */
    public Object[] getHoodShooter(SwerveDriveState state, Pose2d target) {
        Translation2d compensatedTargetLocation = getVirTarget(state, target);
        double compensatedDistanceLength = compensatedTargetLocation.minus(state.Pose.getTranslation()).getNorm();
        return new Object[] {hoodAngleTreeMap.get(compensatedDistanceLength), shooterSpeedTreeMap.get(compensatedDistanceLength), compensatedTargetLocation};
    }

    public void updateAlliance() {
        this.isRedAlliance = MatchState.getAlliance().isPresent() && MatchState.getAlliance().equals(Alliance.RED);
    }

    // public Command updateAllianceCommand() {
        // return runOnce(() -> this.updateAlliance());
    // }

    // public DoubleSupplier getRequiredShooterSpeedHub() {
    //     return () -> shooterSpeedTreeMap.get(getHubDistance());
    // }

    // public DoubleSupplier getRequiredHoodAngleHub() {
    //     return () -> hoodAngleTreeMap.get(getHubDistance());
    // }

    // public double getRequiredShooterSpeedPose(Pose2d pose) {
    //     return shooterSpeedTreeMap.get(this.getRobotDistanceToPose(pose));
    // }

    // public double getRequiredShooterSpeed(double distance) {
    //     return shooterSpeedTreeMap.get(distance);
    // }

    // public double getRequiredHoodAngle(double distance) {
    //     return hoodAngleTreeMap.get(distance);
    // }

    // public double getRequiredHoodAnglePose(Pose2d pose) {
    //     return hoodAngleTreeMap.get(this.getRobotDistanceToPose(pose));
    // }

    
    // public double getRobotDistanceToPose(Pose2d pose) {
    //     return pose.getTranslation().getDistance(networkTablesIO.getNetworkPose().getTranslation());
    // }

    // public double getHubDistance() {
    //     return networkTablesIO.getNetworkPose().getTranslation().getDistance(isRedAlliance ? redHubPose.getTranslation() : blueHubPose.getTranslation());
    // }
}
