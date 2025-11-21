// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.util.sendable.SendableRegistry;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.motorcontrol.Spark;



/**
 * This is a demo program showing the use of the DifferentialDrive class. Runs the motors with
 * arcade steering.
 */
public class Robot extends TimedRobot {

//private final Timer m_timer = new Timer();

  private final Spark m_leftLeader = new Spark(3);
  private final Spark m_rightLeader = new Spark(2);
  private final Spark m_leftFollower = new Spark(0);
  private final Spark m_rightFollower = new Spark(1);

  private final DifferentialDrive m_robotDrive =
      new DifferentialDrive(m_leftLeader::set, m_rightLeader::set);

  private final XboxController m_P1Controller = new XboxController(0);

  // ADIS16470 gyro
  private final ADIS16470_IMU m_gyro = new ADIS16470_IMU();

  // Simple autonomous state machine
  private int autoState = 0;          // 0 = forward, 1 = backward, 2 = turn, 3 = done
  private double stateStartTime = 0;  // timestamp when we entered current state

  /** Called once at the beginning of the robot program. */
  public Robot() {
    SendableRegistry.addChild(m_robotDrive, m_leftLeader);
    SendableRegistry.addChild(m_robotDrive, m_rightLeader);

    // We need to invert one side of the drivetrain so that positive voltages
    // result in both sides moving forward. Depending on how your robot's
    // gearbox is constructed, you might have to invert the left side instead.
    m_rightLeader.setInverted(true);

    m_leftLeader.addFollower(m_leftFollower);
    m_rightLeader.addFollower(m_rightFollower);
  }

  /** This function is run once each time the robot enters autonomous mode. */
  @Override
  public void autonomousInit() {
    //m_timer.restart();
    autoState = 0;
    stateStartTime = Timer.getFPGATimestamp();

    // Zero the gyro at the start of auto
    m_gyro.reset();
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    /*  OLD autonomous code
    // Drive for 2 seconds
    if (m_timer.get() < 2.0) {
      // Drive forwards half speed, make sure to turn input squaring off
      m_robotDrive.arcadeDrive(0.5, 0.0, false);
    } 
    // Then drive backward for next 3 seconds
    else if (m_timer.get() < 5.0) {          // 2s forward + 3s backward = 5s
      m_robotDrive.arcadeDrive(-0.5, 0.0);  // backward
  }
  // Stop after the sequence
    else {
      m_robotDrive.stopMotor(); // stop robot
    }
    */
    double now = Timer.getFPGATimestamp();
    double stateTime = now - stateStartTime;

    switch (autoState) {
        case 0: // drive forward for 2 seconds at half-speed
            if (stateTime < 2.0) {
                m_robotDrive.arcadeDrive(0.5, 0.0);   // forward half-speed, no rotation
            } else {
                m_robotDrive.arcadeDrive(0.0, 0.0);  //stop
                autoState = 1;  //increment the autoState
                stateStartTime = now;
                /*This is not actually resetting the timer.  It is merely declaring this to be a new reference point
                so that the calculation in the next case will result in running for the exact amount of desired time.  This
                essentially eliminates the latency & timer sequencing issues that made the running timer method erratic */ 
            }
            break;

        case 1: // drive backward for 3 seconds at half-speed
            if (stateTime < 3.0) {
                m_robotDrive.arcadeDrive(-0.5, 0.0);
            } else {
                m_robotDrive.arcadeDrive(0.0, 0.0);
                autoState = 2;  //increment the autoState
                stateStartTime = now;

                /*Re-zero gyro here to make the turn
                relative to this moment regardless of previous gyro position.*/
                m_gyro.reset();
            }
            break;

        case 2: // turn ~90 degrees using the gyro
            double angle = m_gyro.getAngle(); // usually Z-rotation in degrees

            // Simple proportional turn: rotate until we reach ~90 deg
            if (Math.abs(angle) < 90.0) {
                // Positive rotate value will turn one way, negative turns the other.
                // Flip sign if it turns the opposite direction you expect.
                m_robotDrive.arcadeDrive(0.0, 0.4);
            } else {
                m_robotDrive.arcadeDrive(0.0, 0.0);
                autoState = 3;
                stateStartTime = now;
            }
            break;

        case 3: // done, just sit still
        default:
            m_robotDrive.arcadeDrive(0.0, 0.0);
            break;
    }
}

  @Override
  public void teleopPeriodic() {
    // Drive with arcade drive.
    // That means that the Y axis drives forward
    // and backward, and the X turns left and right.
    m_robotDrive.arcadeDrive(-m_P1Controller.getLeftY(), -m_P1Controller.getRightX());
  }
}
