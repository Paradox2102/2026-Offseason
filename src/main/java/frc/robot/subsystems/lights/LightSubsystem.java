// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.lights;

import static org.wpilib.units.Units.Seconds;

import java.util.Map;
import java.util.Optional;

import org.wpilib.units.measure.Time;
import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.util.Color;

import frc.robot.Constants.LightConstants;

import java.util.Set;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import frc.robot.lib.commands.Cmds;
import frc.robot.lib.commands.Periodics;

public class LightSubsystem implements Mechanism {
  /** Creates a new LightSubsystem. */
  private AddressableLED m_led = new AddressableLED(LightConstants.k_lightPort);
  public AddressableLEDBuffer m_ledBuffer = new AddressableLEDBuffer(LightConstants.k_lightAmount);
  private LEDPattern m_pattern;
  private Timer m_timer = new Timer();

  private final double k_shift1Time = 10.0;
  private final double k_shift2Time = 35.0;
  private final double k_shift3Time = 60.0;
  private final double k_shift4Time = 85.0;
  private final double k_endShiftTime = 110.0;
  private final double k_matchEndTime = 140.0;

  private boolean m_autoWinOverride = false;
  private boolean m_overrideWon = false;

  private int m_shift = 0;
  private Optional<String> gameData;
  private static final Time k_blinkMagnitude = Seconds.of(0.4);

  private boolean m_isOn = true;
  private boolean m_isScrolling = true;
  public final class LedPatterns {
      public static LEDPattern m_disabledPattern = LEDPattern.steps(Map.of(0, Color.RED, 0.16, Color.BLUE, 0.33, new Color(1.0f, 0.35f, 0.0f),0.49, Color.RED, 0.66, Color.BLUE, 0.83, new Color(1.0f, 0.35f, 0.0f))).scrollAtAbsoluteVelocity(LightConstants.k_disabledVelocity, LightConstants.k_ledSpacing);

      public static LEDPattern m_prideFlag = LEDPattern.steps(Map.of(0, new Color(0.357f, 0.808f, 0.980f), 0.1, new Color(0.961f, 0.663f, 0.722f), 0.2, Color.WHITE, 0.3, new Color(0.961f, 0.663f, 0.722f), 0.4, new Color(0.357f, 0.808f, 0.980f), 0.6, new Color(0.961f, 0.663f, 0.722f), 0.7, Color.WHITE, 0.8, new Color(0.961f, 0.663f, 0.722f), 0.9, new Color(0.357f, 0.808f, 0.980f)));
    }  

  /** Commands v3: a command is one coroutine; initialize, isFinished and end run inside it. */
  private final class ShiftCommand implements Command {

    private final int m_commandShift;
    private final boolean m_odd;
    private final double m_endTime;
    private Color m_color = Color.BLACK;
    
    public ShiftCommand(boolean odd, double endTime, int shift) {
      m_commandShift = shift;
      m_odd = odd;
      m_endTime = endTime;
      System.out.println(String.format("ShiftCommand (%b, %f, %d)", odd, endTime, shift));
      if (shift != 5){
        // new Trigger(() -> m_timer.get() > m_endTime - 3.0).onTrue(new SetPattern(Color.BLUE, true));
      }
    }
    
    @Override
    public String name() {
      return "Shift " + m_commandShift;
    }

    @Override
    public Set<Mechanism> requirements() {
      return Set.of();
    }

    @Override
    public void run(Coroutine coroutine) {
      initialize();
      while (!isFinished()) {
        coroutine.yield();
      }
      end(false);
    }

    @Override
    public void onCancel() {
      end(true);
    }

    public void initialize() {
      System.out.println("initialize");
      if (m_commandShift == 0){
        m_timer.reset();
      }
      m_timer.start();
      m_color = getColor();
      // if(getColor() == Color.PURPLE){
      //   m_pattern = LedPatterns.m_prideFlag;
      // } else {
        // applyPattern(m_color, false);
      // }  
    }
    
    public Color getColor(){
      Color color;
      if ((m_commandShift != 0 && m_commandShift != 5) && gameData != null){
        if (m_odd) {
          color = getWonAuto() ? Color.RED : Color.GREEN;
        }
        else {
          color = getWonAuto() ? Color.GREEN : Color.RED;
        }
      }
      else{
        color = Color.PURPLE;
      }
      return color;
    }
    public void end(boolean interrupted) {
        m_shift ++;
    }
    public void putShiftTime(double shift) {
      Telemetry.log("Time Until Shift", round(shift - m_timer.get()));
    }
    public double round(double number) {
      double biigerNumber = Math.floor(number * 10);
      return (biigerNumber) / 10;
    }
    public boolean isFinished() {
      switch(m_commandShift) {
        case 0:
          putShiftTime(k_shift1Time);
          return m_timer.get() > k_shift1Time;
          
        case 1:
          putShiftTime(k_shift2Time);
          return m_timer.get() > k_shift2Time;

        case 2:
          putShiftTime(k_shift3Time);
          return m_timer.get() > k_shift3Time;

        case 3:
          putShiftTime(k_shift4Time);
          return m_timer.get() > k_shift4Time;

        case 4:
          putShiftTime(k_endShiftTime);
          return m_timer.get() > k_endShiftTime;

        case 5:
          putShiftTime(k_matchEndTime);
          return m_timer.get() > k_matchEndTime;

        default:
          return true;

      }
    }
  }

  // public class SetPattern extends Command {
  //   private Color m_color;
  //   private boolean m_blinking;
  //   public SetPattern(Color color, boolean blinking) {
  //     m_color = color;
  //     m_blinking = blinking;
  //   }
  //   @Override
  //   public void initialize() {
  //     // applyPattern(m_color, m_blinking);
  //   }
  // }
  // public void applyPattern(Color color, boolean blinking) {
  //   m_pattern = LEDPattern.solid(color);
  //     if (blinking) {
  //       m_pattern = m_pattern.blink(k_blinkMagnitude);
  //       System.out.println("Setting Pattern to Blinking");
  //     }
  //     System.out.println("applying pattern to LED");
  //     m_pattern.applyTo(m_ledBuffer);
  // }
  public LightSubsystem() {
    // SmartDashboard.putData(Commands.runOnce(() -> {
    //     m_isOn = !m_isOn;
    //   })
    //   .withName("Toggle Lights")
    //   .ignoringDisable(true));

      // RobotContainer.m_telemetry.(Commands.runOnce(() -> {
      //   m_isScrolling = !m_isScrolling;
      //   LedPatterns.m_disabledPattern = LEDPattern.steps(Map.of(0, Color.RED, 0.16, Color.BLUE, 0.33, new Color(1.0f, 0.35f, 0.0f),0.49, Color.RED, 0.66, Color.BLUE, 0.83, new Color(1.0f, 0.35f, 0.0f))).scrollAtAbsoluteVelocity(m_isScrolling ? LightConstants.k_disabledVelocity : MetersPerSecond.of(0), LightConstants.k_ledSpacing);
      // })
      // .withName("Toggle Disable Scrolling")
      // .ignoringDisable(true));
    // m_led.setLength(LightConstants.k_lightAmount);
    // m_led.setData(m_ledBuffer);

    // m_led.setStart(LightConstants.k_lightAmount);
    new Trigger(() -> RobotState.isTeleop() && !RobotState.isDisabled()).onTrue(Command.parallel(new ShiftCommand(false, k_shift1Time, 0), Cmds.loop("Shift Reset", () -> m_shift = 0)).named("Shift 0"));
    new Trigger(() -> m_timer.get() > k_shift1Time).onTrue(new ShiftCommand(true, k_shift2Time, 1));
    new Trigger(() -> m_timer.get() > k_shift2Time).onTrue(new ShiftCommand(false, k_shift3Time, 2));
    new Trigger(() -> m_timer.get() > k_shift3Time).onTrue(new ShiftCommand(true, k_shift4Time, 3));
    new Trigger(() -> m_timer.get() > k_shift4Time).onTrue(new ShiftCommand(false, k_endShiftTime, 4));
    new Trigger(() -> m_timer.get() > k_endShiftTime).onTrue(new ShiftCommand(false, k_matchEndTime, 5));
    Periodics.register(this::periodic);
  }

  /** Every loop (registered with {@link Periodics}). */
  public void periodic() {
    
    if (m_isOn){
      gameData = MatchState.getGameData();
      if (RobotState.isDisabled()){
        m_pattern = LedPatterns.m_disabledPattern;
      }
      if (m_pattern != null){
        m_pattern.applyTo(m_ledBuffer);
      }
    }else{
      m_pattern = LEDPattern.solid(Color.BLACK);
      m_pattern.applyTo(m_ledBuffer);
    }
    
    m_led.setData(m_ledBuffer);

    Telemetry.log("Won Auto?", getWonAuto());
  }
  /**
   * Using the current shift, estimated through a timer, It will return if the alliance hub is currently active.
   * @return Boolean returning the current active hub
   */
  public boolean hubIsActive(){
    switch (m_shift) {
      case 0:
        return true;
      case 1:
        return !getWonAuto();
      case 2:
        return getWonAuto();
      case 3:
        return !getWonAuto();
      case 4:
        return getWonAuto();
      case 5:
        return true;
      default:
        return false;
    }
  }
  /**
   * It gets the game specific message and using that determines what side won auto.
   * Note: This is untested since we don't have a driver station for testing.
   * @return Boolean returning whether your current alliance won Auto
   */
  public boolean getWonAuto() {
    if (m_autoWinOverride){
      return m_overrideWon;
    }
    if (gameData.isPresent()) {
      switch (gameData.get().charAt(0)) {
        case 'B':
          if (MatchState.getAlliance().get() == Alliance.BLUE) {
            return true;
          }
          else {
            return false;
          }
        case 'R':
          if (MatchState.getAlliance().get() == Alliance.RED) {
            return true;
          }
          else {
            return false;
          }
        default:
          return true;
      }
    }
    else {
      return false;
    }
  }

  public Command overrideWonAuto(boolean wonAuto){
    return Cmds.once("Override Won Auto", () -> {
      m_autoWinOverride = true;
      m_overrideWon = wonAuto;
    });
  }
}
