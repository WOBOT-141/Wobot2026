// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;

/** Add your docs here. */
public interface IBotSelector {
    String getName();
    
    double getfrontLeftOffset();

    double getbackLeftOffset();

    double getbackRightOffset();

    double getfrontRightOffset();

    Translation2d getfrontLeftLocation();

    Translation2d getfrontRightLocation();

    Translation2d getbackLeftLocation();

    Translation2d getbackRightLocation();

    double getCameraOffset();

    double rotationsPerInch_rot();
} 