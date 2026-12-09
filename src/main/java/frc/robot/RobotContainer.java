// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Optional;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.TeleopDrive;
import frc.robot.subsystems.AprilTagFinder;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.FieldMap;
import frc.robot.subsystems.FieldMapDisplay;
import frc.robot.subsystems.Localizer;
import frc.robot.subsystems.OI;
import frc.robot.subsystems.ZoneFinder;
import frc.robot.utilities.DashboardNames;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link Robot} periodic methods (other than the
 * scheduler calls). Instead, the structure of the robot (including subsystems,
 * commands, and trigger mappings) should be declared here.
 */
public class RobotContainer
{
  public static final String noLevelAuto = "No Auto";
  public static final String startLine = "Start Line";
  public static final String centerHub = "CenterHub";
  public static final String centerDepotOutpost = "CenterDepotOutpost";
  public static final String centerDepotClimb = "CenterDepotClimb";
  public static final String rightBumpSteal = "RightBumpSteal";
  public static final String rightTrenchHalfOutpost = "RightTrenchHalfOutpost";
  public static final String rightTrenchHalfDouble = "RightTrenchHalfDouble";
  public static final String rightTrenchHalfDoubleBump = "RightTrenchHalfDoubleBump";
  public static final String leftTrenchHalfDouble = "LeftTrenchHalfDouble";
  public static final String leftTrenchHalfDoubleBump = "LeftTrenchHalfDoubleBump";
  public static final String leftBumpFull = "LeftBumpFull";
  public static final String basicTest = "BasicTest";
  public static final String basicAuto = "BasicAuto";
  public static final String rightBumpFollow = "RightBumpFollow";
  public static final String leftBumpFollow = "LeftBumpFollow";

  private final SendableChooser<String> levelChooser = new SendableChooser<>();

  private boolean haveTraj = false;
  private String autoTraj = "none";

  // Create these subsystems first!
  private final OI oi = new OI();
  private final Drivetrain drivetrain = new Drivetrain();


  private final FieldMap fieldMap = new FieldMap();
  private final AprilTagFinder tagFinder = new AprilTagFinder();
  private final Localizer localizer = new Localizer(drivetrain, tagFinder);
  private final FieldMapDisplay fieldDisplay = new FieldMapDisplay(drivetrain, localizer, fieldMap);
  private final ZoneFinder zoneFinder = new ZoneFinder(localizer);

  private Optional<Trajectory<SwerveSample>> trajectory = Optional.empty();

  // Just used for launching test commands, separate from OI and other controls.
  private final CommandXboxController operatorController = new CommandXboxController(1);

  private boolean controlBindings = false;

  private final double startDelaySeconds = 0.0;

  public RobotContainer()
  {
    System.err.println("\tDrivetrain created...");


    // System.err.println("\tShooter table created...");
    // System.err.println("\tIntake created...");
    // System.err.println("\tDumper Blocker created...");
    // System.err.println("\tCollector created...");
    // System.err.println("\tSpindexer created...");
    // System.err.println("\tKicker created...");
    // System.err.println("\tShooterHood created...");
    // System.err.println("\tFlywheel created...");
    // System.err.println("\tBling created...");

    System.err.println("Mechanisms created...");

    // Default commands are assigned in teleopInit(), after all subsystems are created, to avoid
    // using uninitialized subsystems in default commands.

    System.err.println("\tDefault commands assigned...");

    // Autonomous Chooser:
    levelChooser.setDefaultOption("No Level", noLevelAuto);
    levelChooser.addOption("Start_Line", startLine);
    levelChooser.addOption("Center_Hub", centerHub);
    levelChooser.addOption("Center_Depot_Outpost", centerDepotOutpost);
    levelChooser.addOption("Center_Depot_Climb", centerDepotClimb);
    levelChooser.addOption("Right_Bump_Steal", rightBumpSteal);
    levelChooser.addOption("Right_Trench_Half_Outpost", rightTrenchHalfOutpost);
    levelChooser.addOption("Right_Trench_Half_Double", rightTrenchHalfDouble);
    levelChooser.addOption("Right_Trench_Half_Double_Bump", rightTrenchHalfDoubleBump);
    levelChooser.addOption("Left_Trench_Half_Double", leftTrenchHalfDouble);
    levelChooser.addOption("Left_Trench_Half_Double_Bump", leftTrenchHalfDoubleBump);
    levelChooser.addOption("Outliers_Right", leftBumpFull);
    levelChooser.addOption("Basic Test", basicTest);
    levelChooser.addOption("Basic Auto", basicAuto);
    levelChooser.addOption("Right_Bump_Follow", rightBumpFollow);
    levelChooser.addOption("Left_Bump_Follow", leftBumpFollow);

    SmartDashboard.putData(DashboardNames.AUTO_LEVEL_CHOOSER.getKey(), levelChooser);

    SmartDashboard.putNumber(DashboardNames.AUTO_START_DELAY.getKey(), startDelaySeconds);

    // Configure the button bindings
    configureBindings();
    System.err.println("Controller bindings configured...");
  }

  public Command getAutonomousCommand()
  {
    try {
      // Grab our delay in seconds:
      double delay = SmartDashboard.getNumber(DashboardNames.AUTO_START_DELAY.getKey(), 0.0);
      System.err.println("**Auto Start Delay(s): " + delay);

    } catch (RuntimeException e) {
      System.err.println("Get Autonomous Command Threw Exception");
      return Commands.idle(); // A do-nothing command from the commands factory.
    }

    return Commands.idle(); // Do nothing.
  }

  // Called from Robot
  public void disabledInit()
  {
    haveTraj = false;
  }

  public boolean disabledPeriodic()
  {
    return loadTrajectory();
  }

  public boolean loadTrajectory()
  {
    String selected = levelChooser.getSelected();
    if (selected.equals(centerDepotOutpost)
        || selected.equals(centerDepotClimb)
        || selected.equals(rightBumpSteal)
        || selected.equals(rightTrenchHalfOutpost)
        || selected.equals(rightTrenchHalfDouble)
        || selected.equals(rightTrenchHalfDoubleBump)
        || selected.equals(leftTrenchHalfDouble)
        || selected.equals(leftTrenchHalfDoubleBump)
        || selected.equals(leftBumpFull)
        || selected.equals(basicTest)) {
      autoTraj = selected;
      SmartDashboard.putNumber(DashboardNames.AUTO_GRABBED_CHOREO.getKey(), edu.wpi.first.wpilibj.Timer.getFPGATimestamp());
      trajectory = Choreo.loadTrajectory(selected);
    }
    return trajectory.isPresent();
  }

  // Called from Robot
  public void teleopInit()
  {
    // Default commands are assigned here after all subsystems are created, to avoid using
    // uninitialized subsystems in default commands.
    drivetrain.setDefaultCommand(new TeleopDrive(drivetrain, oi, localizer));

      new edu.wpi.first.wpilibj2.command.button.Trigger(() -> {
          boolean aPressed = oi.getOperatorAButton();
          if (aPressed) {
            System.out.println("DEBUG: Operator A Button Pressed");
          }
          return aPressed;
      });

      controlBindings = true;
    }

      // Parking brake: toggle with driver B button
    //   new edu.wpi.first.wpilibj2.command.button.Trigger(() -> {
    //       boolean bPressed = oi.getDriverBButton();
    //       if (bPressed) {
    //           System.err.println("DEBUG: Driver B button pressed! Current brake state: " + drivetrain.getParkingBrake());
    //       }
    //       return bPressed;
    //   })
    //       .onTrue(edu.wpi.first.wpilibj2.command.Commands.runOnce(() -> {
    //           System.err.println("DEBUG: Executing parking brake toggle");
    //           drivetrain.parkingBrake(!drivetrain.getParkingBrake());
    //           System.err.println("DEBUG: Parking brake toggled to: " + drivetrain.getParkingBrake());
    //       }, drivetrain));

    //   controlBindings = true;
    // }
  

  private void configureBindings()
  {
    // Command bindings moved to teleopInit().
  }

  // Called from Robot
  public void testInit(){}

  public void setHubActive(boolean active)
  {
    oi.setHubActive(active);
  }

  public boolean getHaveTraj()
  {
    return haveTraj;
  }

  public void setHaveTraj(boolean haveTraj)
  {
    this.haveTraj = haveTraj;
  }

  public String getAutoTraj()
  {
    return autoTraj;
  }
}
