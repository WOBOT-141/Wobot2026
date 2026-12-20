// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

/** Add your docs here. */
public class SummerBot implements IBotSelector {
    double frontLeftOffset;
    double backLeftOffset;
    double backRightOffset;
    double frontRightOffset;
    double distToFront;

    double frontLeftLocationX;
    double frontLeftLocationY;
    double backLeftLocationX;
    double backLeftLocationY;
    double frontRightLocationX;
    double frontRightLocationY;
    double backRightLocationX;
    double backRightLocationY;

    double driveGearRatio;
    double wheelCircumference_in;

    public SummerBot() {
        distToFront = 15.25;

        frontLeftOffset = 0.444092; // 9
        backLeftOffset = 0.174316; // 10
        frontRightOffset = 0.008301; // 11
        backRightOffset = 0.088867; // 12 

        backLeftLocationX = Units.inchesToMeters(-18.25);
        backLeftLocationY = Units.inchesToMeters(18.25);
        backRightLocationX = Units.inchesToMeters(-18.25);
        backRightLocationY = Units.inchesToMeters(-18.25);
        frontLeftLocationX = Units.inchesToMeters(18.25);
        frontLeftLocationY = Units.inchesToMeters(18.25);
        frontRightLocationX = Units.inchesToMeters(18.25);
        frontRightLocationY = Units.inchesToMeters(-18.25);
        
        // backLeftOffset = 0.444092; // 9
        // backRightOffset = 0.174316; // 10
        // frontLeftOffset = 0.008301; // 11
        // frontRightOffset = 0.088867; // 12 

        driveGearRatio = 6.12;
        wheelCircumference_in = 3.88 * Math.PI;
    }

    @Override
    public double getfrontLeftOffset() {
        return frontLeftOffset;
    }

    @Override
    public double getbackLeftOffset() {
        return backLeftOffset;
    }

    @Override
    public double getbackRightOffset() {
        return backRightOffset;
    }

    @Override
    public double getfrontRightOffset() {
        return frontRightOffset;
    }
    
    @Override
    public Translation2d getfrontLeftLocation() {
        Translation2d location = new Translation2d(frontLeftLocationX, frontLeftLocationY);
        return location;
    }

    @Override
    public Translation2d getfrontRightLocation() {
        Translation2d location = new Translation2d(frontRightLocationX, frontRightLocationY);
        return location;
    }

    @Override
    public Translation2d getbackLeftLocation() {
        Translation2d location = new Translation2d(backLeftLocationX, backLeftLocationY);
        return location;
    }

    @Override
    public Translation2d getbackRightLocation() {
        Translation2d location = new Translation2d(backRightLocationX, backRightLocationY);
        return location;
    } 

    @Override
    public String getName() {
        return "SummerBot";
    }

    @Override
    public double rotationsPerInch_rot() {
        return driveGearRatio / wheelCircumference_in;
    }

    @Override
    public double getCameraOffset() {
        return 12;
    }
}
