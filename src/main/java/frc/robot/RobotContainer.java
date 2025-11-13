// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.function.Consumer;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.AlignToTag;
import frc.robot.commands.AlignToTagRelative;
import frc.robot.commands.CANdleObserver;
import frc.robot.commands.LidarAlign;
import frc.robot.commands.SmartAlign;
import frc.robot.commands.TeleopDrive;
import frc.robot.subsystems.AprilTagFinder;
import frc.robot.subsystems.CommandStates;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.FieldMap;
import frc.robot.subsystems.Lidar;
import frc.robot.subsystems.Localizer;
import frc.robot.subsystems.MapDisplay;
import frc.robot.subsystems.OI;
import frc.robot.subsystems.CANdleControl;

public class RobotContainer implements Consumer<String> // need the interface for onChange
{
  private final Drivetrain m_drivetrain = new Drivetrain();
  private final OI m_OI = new OI();
  private final AprilTagFinder m_aprilTagFinder = new AprilTagFinder();
  private final Field2d m_field = new Field2d();
  private final FieldMap m_fieldMap = new FieldMap();
  private final Localizer m_localizer = new Localizer(m_drivetrain, m_fieldMap, m_aprilTagFinder);
  private final MapDisplay m_MapDisplay = new MapDisplay(m_drivetrain, m_localizer, m_fieldMap);
  private final Lidar m_lidar = new Lidar();
  //private final Lidar m_lidar = null; // Disabled temporarily.
  private final CANdleControl m_CANdleControl = new CANdleControl();
  private final CommandStates m_commandStates = new CommandStates();

  private final AlignToTag cmd_alignToTag = new AlignToTag(m_drivetrain, m_localizer, m_fieldMap, m_MapDisplay, m_commandStates, true, 0, -1);
  private final CANdleObserver cmd_candleObserver = new CANdleObserver(m_CANdleControl, m_OI, m_commandStates, m_drivetrain);
  private final LidarAlign cmd_lidarAlign = new LidarAlign(m_lidar, m_drivetrain, m_commandStates);
  private final AlignToTagRelative cmd_localAlign = new AlignToTagRelative(m_drivetrain, m_aprilTagFinder, m_commandStates, 0, 0);
  private final TeleopDrive cmd_teleopDrive = new TeleopDrive(m_drivetrain, m_OI, m_aprilTagFinder, m_localizer, m_lidar);
  private final SmartAlign cmd_smartAlignReefLeft = new SmartAlign(m_drivetrain, m_localizer, m_commandStates, m_fieldMap, m_MapDisplay, m_lidar, m_aprilTagFinder, -1);
  private final SmartAlign cmd_smartAlignReefRight = new SmartAlign(m_drivetrain, m_localizer, m_commandStates, m_fieldMap, m_MapDisplay, m_lidar, m_aprilTagFinder, 1);
  private final SmartAlign cmd_smartAlignSource = new SmartAlign(m_drivetrain, m_localizer, m_commandStates, m_fieldMap, m_MapDisplay, m_lidar, m_aprilTagFinder, 2);
  private final SmartAlign cmd_smartAlignReefCenter = new SmartAlign(m_drivetrain, m_localizer, m_commandStates, m_fieldMap, m_MapDisplay, m_lidar, m_aprilTagFinder, 0);

  private boolean isRed;
  private int level;
  private boolean isRainbow = false;

  public boolean haveInitStartPos = false;

  private final SendableChooser<String> m_positionChooser = new SendableChooser<>();
  private static final String noPosition = "No Position";
  private static final String rightPosition = "Right Auto";
  private static final String leftPosition = "Left Auto";
  private static final String centerPosition = "Center Auto";
  private static final String centerPositionX = "Center Auto X";
  private static final String testAuto = "Test Auto";

  public RobotContainer() 
  {
    CommandScheduler.getInstance().setDefaultCommand(m_drivetrain, cmd_teleopDrive);
    CommandScheduler.getInstance().setDefaultCommand(m_CANdleControl, cmd_candleObserver);

    SmartDashboard.putData(m_drivetrain);
    SmartDashboard.putData(m_OI);
    SmartDashboard.putData("Field", m_field);
    SmartDashboard.putData(m_localizer);

    m_positionChooser.setDefaultOption("No Position", noPosition);
    m_positionChooser.addOption("Right Position", rightPosition);
    m_positionChooser.addOption("Left Position", leftPosition);
    m_positionChooser.addOption("Center Position", centerPosition);
    m_positionChooser.addOption("Center Position X", centerPositionX);
    m_positionChooser.addOption("Test Auto", testAuto);

    SmartDashboard.putData("Position Chooser", m_positionChooser);

    m_positionChooser.onChange(this::accept); // this is so we can reset the start position

    configureBindings();
  }

  private void configureBindings() {
    Trigger tagCenterAlign = new Trigger(m_OI::getDriverAButton);
      tagCenterAlign.whileTrue(cmd_smartAlignReefCenter);

    Trigger sourceAlign = new Trigger(m_OI::getDriverBButton);
      sourceAlign.whileTrue(cmd_smartAlignSource);

    Trigger tagLeftAlign = new Trigger(m_OI::getDriverXButton);
      tagLeftAlign.whileTrue(cmd_smartAlignReefLeft);
    
    Trigger tagRightAlign = new Trigger(m_OI::getDriverYButton);
      tagRightAlign.whileTrue(cmd_smartAlignReefRight);

    Trigger localAlign = new Trigger(m_OI::getDriverMenuButton);
      localAlign.whileTrue(cmd_localAlign);
  } 

  public void autonomousInit()
  {
    m_CANdleControl.clearAnim();
    // m_floorPickupPivot.setRotatorPos(0);
  }

    public Command getAutonomousCommand() 
  {
    return null;
  }

  public void printAllFalseDiagnostics()
  {
    boolean isDisabled = DriverStation.isDisabled();
    boolean allOK = true;
    // Set allOK to the results of the printDiagnostics method for each subsystem, separated by &&
    allOK = true;
    //TODO: Add each subsystem
    SmartDashboard.putBoolean("Engine light", allOK);
  }

  public Command getTeleopCommand()
  {
    return null;
  }

  public Command getDisabledCommand() 
  {
    return null;
  }

  public void disabledInit() 
  {
    
    m_CANdleControl.clearAnim();
    haveInitStartPos = false;
  }

  public boolean findStartPos() 
  {
      if(!DriverStation.getAlliance().isPresent() || m_positionChooser.getSelected().equals("No Position")) {
        return false;
      }

      //create a bool for pose is set
      double centerY = 4.026;
      int allianceSign = 1;
      String initPosition = m_positionChooser.getSelected();
      
      double centerX = 8.774; // this is the default 
      double startLineOffset = 12.227 -8.774 - 2.24; //id 10 x value - center x value - offset from reef to startline
      Pose2d startPos = new Pose2d();
      SmartDashboard.putString("Alliance", "None");
  
      if(DriverStation.getAlliance().isPresent())
      {
        DriverStation.Alliance alliance = DriverStation.getAlliance().get();
        if(alliance == Alliance.Blue) {
          allianceSign = -1;
        }
        if (initPosition.equals(leftPosition)) {
          centerY -= allianceSign * 2.013;
        }
        else if(initPosition.equals(rightPosition)) {
          centerY += allianceSign * 2.013;
        }
  
        if (alliance == Alliance.Blue)
       {
          isRed = false;
          SmartDashboard.putString("Alliance", "Blue");
          // startPos = new Pose2d(centerX - startLineOffset, centerY, new Rotation2d(Math.PI)); //startline
          startPos = new Pose2d(centerX - startLineOffset, centerY, new Rotation2d(Math.PI)); //startline
        }
        else if (alliance == Alliance.Red)
        { 
          isRed = true;
          SmartDashboard.putString("Alliance", "Red");
          startPos = new Pose2d(centerX + startLineOffset, centerY, new Rotation2d(0)); //startline
        }
        else
        {
          return false;
          // SmartDashboard.putString("Alliance", "Null");
          // isRed = false;
          // startPos = new Pose2d(0, 0, new Rotation2d(0));
        }
        m_drivetrain.resetOdometry(startPos);
        m_localizer.resetPose(startPos);
        SmartDashboard.putNumber("RobotContainer/Start Pose X", startPos.getX());
        SmartDashboard.putNumber("RobotContainer/Start Pose Y", startPos.getY());
        SmartDashboard.putNumber("RobotContainer/Start Pose Rotation", startPos.getRotation().getRadians());
        SmartDashboard.putBoolean("Alliance", isRed); //True = Red, False = Blue ***NEED TO EDIT ON ELASTIC
        return true;
      }
      return false;
  }

  public boolean disabledPeriodic() 
  { 
    return findStartPos();
  }

  @Override
  public void accept(String t) // gets called every time the selected position changes so the start position is reinitialized
  {
    haveInitStartPos = false;  
  }
}
