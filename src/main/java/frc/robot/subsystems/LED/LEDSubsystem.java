package frc.robot.subsystems.LED;

import org.wpilib.command2.SubsystemBase;
import frc.robot.generated.TunerConstants;

import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.hardware.CANdle;

import static org.wpilib.units.Units.*;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StripTypeValue;

import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.util.Color;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Command;



public class LEDSubsystem extends SubsystemBase {
    private final  int CANdleID = 4;

    private static final RGBWColor WHITE = new RGBWColor(255, 255, 255).scaleBrightness(0.5f);
    private static final RGBWColor GREEN = new RGBWColor(0, 217, 0, 0);
    private static final RGBWColor VIOLET = RGBWColor.fromHSV(Degrees.of(270), 0.9, 0.8);
    private static final RGBWColor RED = RGBWColor.fromHex("#D9000000").orElseThrow();
    private static final RGBWColor BLUE = new RGBWColor(0, 0, 217, 0);

    /*
     * Start and end index for LED animations.
     * 0-7 are onboard, 8-66 are an external strip.
     * CANdle supports 8 animation slots (0-7).
     */

    private static final int kSlot0StartIdx = 0;
    private static final int kSlot0EndIdx = 7;

    private static final int kSlot1StartIdx = 8;
    private static final int kSlot1EndIdx = 66;

    private final CANdle m_candle = new CANdle(CANdleID, TunerConstants.kCANBus);

    private AnimationType m_anim0State = AnimationType.None;
    private AnimationType m_anim1State = AnimationType.None;

    private final Selectable<AnimationType> m_anim0Chooser = new Selectable<>();
    private final Selectable<AnimationType> m_anim1Chooser = new Selectable<>();


    public LEDSubsystem() {
        var cfg = new CANdleConfiguration();
        cfg.LED.StripType = StripTypeValue.GRB;
        cfg.LED.BrightnessScalar = 0.5;
        m_candle.getConfigurator().apply(cfg);
        /* clear all previous animations */
        for (int i = 0; i < 8; ++i) {
            m_candle.setControl(new EmptyAnimation(i));
        }
        /* set the onboard LEDs to a solid color */
        m_candle.setControl(new SolidColor(0, 3).withColor(GREEN));
        m_candle.setControl(new SolidColor(4, 7).withColor(WHITE));

        //seems to assign different animation types for different sections of the lights.- not sure if it breaks if we try something not explictly added
        //not sure if we can add our own custom types
        /* add animations to chooser for slot 0 */
        // m_anim0Chooser.addDefault("Color Flow", AnimationType.ColorFlow);
        m_anim0Chooser.addDefault("Rainbow", AnimationType.Rainbow);
        m_anim0Chooser.add("Rainbow", AnimationType.Rainbow);
        m_anim0Chooser.add("Twinkle", AnimationType.Twinkle);
        m_anim0Chooser.add("Twinkle Off", AnimationType.TwinkleOff);
        m_anim0Chooser.add("Fire", AnimationType.Fire);
        m_anim0Chooser.add("Blue", AnimationType.Blue);
        m_anim0Chooser.add("Violet", AnimationType.Violet);
        m_anim0Chooser.add("White", AnimationType.White);

        /* add animations to chooser for slot 1 */
        m_anim1Chooser.addDefault("Larson", AnimationType.Larson);
        m_anim1Chooser.add("RGB Fade", AnimationType.RgbFade);
        m_anim1Chooser.add("Single Fade", AnimationType.SingleFade);
        m_anim1Chooser.add("Strobe", AnimationType.Strobe);
        m_anim1Chooser.add("Fire", AnimationType.Fire);
        m_anim1Chooser.add("Color Flow", AnimationType.ColorFlow);
        m_anim1Chooser.add("Rainbow", AnimationType.Rainbow);
        m_anim1Chooser.add("Twinkle", AnimationType.Twinkle);
        m_anim1Chooser.add("Blue", AnimationType.Blue);
        m_anim1Chooser.add("Violet", AnimationType.Violet);
        m_anim1Chooser.add("White", AnimationType.White);
        m_anim1Chooser.add("Green", AnimationType.Green);

        Tunables.publish("Animation 0", m_anim0Chooser);
        Tunables.publish("Animation 1", m_anim1Chooser);
    }

    /*  doesnt work but ideally sets a solid color(currently hard coded to violet) for the lights between startIdx and endIdx */
    public void setLights(int startIdx,int endIdx){
        for (int i=startIdx;i<endIdx;i++){
            m_candle.setControl(new EmptyAnimation(i));
        }
        m_candle.setControl(new SolidColor(startIdx, endIdx).withColor(GREEN));
    }

    /* sets the animation for a given slot(0 or 1) to a set of predefined types */
    public void setAnimation(AnimationType type, int slot) {
        int startIdx, endIdx;//gets start location and end location for different light sections
        if (slot == 0) {
            startIdx = kSlot0StartIdx;
            endIdx = kSlot0EndIdx;
        } else if (slot == 1) {
            startIdx = kSlot1StartIdx;
            endIdx = kSlot1EndIdx;
        }
        else {
            startIdx = 0;
            endIdx = 66;
        }


        switch (type) {
            // Still need to add all animation types,is incomplete as is
                default:
                case ColorFlow:
                    m_candle.setControl(
                        new ColorFlowAnimation(startIdx, endIdx).withSlot(slot)
                            .withColor(VIOLET)
                    );
                    break;
                case Rainbow:
                    m_candle.setControl(
                        new RainbowAnimation(startIdx, endIdx).withSlot(slot)
                    );
                    break;
                case Twinkle:
                    m_candle.setControl(
                        new TwinkleAnimation(startIdx, endIdx).withSlot(slot)
                            .withColor(VIOLET)
                    );
                    break;
                case TwinkleOff:
                    m_candle.setControl(
                        new TwinkleOffAnimation(startIdx, endIdx).withSlot(slot)
                            .withColor(VIOLET)
                    );
                    break;
                case Fire:
                    m_candle.setControl(
                        new FireAnimation(startIdx, endIdx).withSlot(slot)
                    );
                    break;
                case Larson:
                    m_candle.setControl(
                        new LarsonAnimation(startIdx, endIdx).withSlot(slot)
                            .withColor(VIOLET)
                    );
                    break;
                case Blue:
                    m_candle.setControl(new EmptyAnimation(slot));
                    m_candle.setControl(
                        new SolidColor(startIdx, endIdx).withColor(BLUE)
                    );
                    break;
                case Violet:
                    m_candle.setControl(new EmptyAnimation(slot));
                    m_candle.setControl(
                        new SolidColor(startIdx, endIdx).withColor(VIOLET)
                    );
                    break;
                case White:
                    m_candle.setControl(new EmptyAnimation(slot));
                    m_candle.setControl(
                        new SolidColor(startIdx, endIdx).withColor(WHITE)
                    );
                    break;
                case None:
                    m_candle.setControl(new EmptyAnimation(slot));
                     break;
                case Green:
                    m_candle.setControl(new EmptyAnimation(slot));
                    m_candle.setControl(
                        new SolidColor(startIdx, endIdx).withColor(GREEN)
                    );
                    break;

                case Red:
                    m_candle.setControl(new EmptyAnimation(slot));
                    m_candle.setControl(
                        new SolidColor(startIdx, endIdx).withColor(RED)
                    );
                     break;

        }
    }

    public Command animate(AnimationType type, int slot) {
        return Commands.runOnce(() -> setAnimation(type, slot));
    }



    @Override
    public void periodic() {

        /* if the selection for slot 0 changes, change animations */
        // final var anim0Selection = m_anim0Chooser.getSelected();
        // if (anim0Selection != null && m_anim0State != anim0Selection) {
        //     m_anim0State = anim0Selection;

        //     setAnimation(m_anim0State, 0);
        // }

        // /* if the selection for slot 1 changes, change animations */
        // final var anim1Selection = m_anim1Chooser.getSelected();
        // if (anim1Selection != null && m_anim1State != anim1Selection) {
        //     m_anim1State = anim1Selection;

        //     setAnimation(m_anim1State, 1);

        // }
    }

}