package frc.robot.subsystems;

import static frc.robot.util.PhoenixUtil.*;


import org.wpilib.math.util.MathUtil;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.WaitCommand;
import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import frc.robot.generated.TunerConstants;

public class Indexer extends SubsystemBase{    

    private TalonFX tornado;
    private TalonFX dustdevil;
    private TalonFX hotdog;

    private TalonFXConfiguration tornadoConfig;
    private TalonFXConfiguration dustdevilConfig;
    private TalonFXConfiguration hotdogConfig;

    private static final Slot0Configs tornadoGains = new Slot0Configs()
        .withKP(0.0).withKI(0).withKD(0.0)
        .withKS(0.01).withKV(2).withKA(0).
        withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);

    private static final Slot0Configs dogGains = new Slot0Configs().
        withKP(0.1).withKI(0).withKD(0.5)
        .withKS(0.01).withKV(2).withKA(0).
        withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
    
    public Indexer() {
        tornado = new TalonFX(TunerConstants.tornadoMotorID, TunerConstants.kCANBus2);
        dustdevil = new TalonFX(TunerConstants.dustdevilMotorID, TunerConstants.kCANBus2);
        hotdog = new TalonFX(TunerConstants.hotdogMotorID, TunerConstants.kCANBus2);

        tornadoConfig = new TalonFXConfiguration();
        dustdevilConfig = new TalonFXConfiguration();
        hotdogConfig = new TalonFXConfiguration();

        tornadoConfig.Slot0 = tornadoGains;
        dustdevilConfig.Slot0 = tornadoGains;
        hotdogConfig.Slot0 = dogGains;

        tornadoConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        dustdevilConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        hotdogConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        tornado.getConfigurator().apply(tornadoConfig, 0.25);
        dustdevil.getConfigurator().apply(dustdevilConfig, 0.25);
        hotdog.getConfigurator().apply(hotdogConfig, 0.25);

        dustdevil.setControl(new Follower(tornado.getDeviceID(), MotorAlignmentValue.Opposed));
    }

    public void setSpindex(double velocity) {
        tornado.setThrottle(velocity);
    }

    public void setSpindexRPS(double rps) {
        tornado.setControl(new VelocityVoltage(rps));
    }

    public void setHotdog(double velocity) {
        hotdog.setThrottle(velocity);
    }

    public void setHotdogRPS(double rps) {
        hotdog.setControl(new VelocityVoltage(rps));
    }

    public void stopIndexer() {
        tornado.stopMotor();
        hotdog.stopMotor();
        }

    public Command setSpindexCommand(double fractional) {
        return Commands.runOnce(() -> setSpindex(fractional));
    }

    public Command setHotdogCommand(double fractional) {
        return Commands.runOnce(() -> setHotdog(fractional));
    }

    public Command setSpindexRPSCommand(double rps) {
        return Commands.runOnce(() -> setSpindexRPS(rps));
    }

    public Command setHotdogRPSCommand(double rps) {
        return Commands.runOnce(() -> setHotdogRPS(rps));
    }

    public Command activatePorknado(double velocity, double hotdogVelocity) {
        return Commands.parallel(
            Commands.runOnce(() -> setSpindex(velocity)),
            Commands.runOnce(() -> setHotdog(hotdogVelocity))
        ); 
    }

     public Command stopCommand() {
        return Commands.runOnce(() -> stopIndexer());
    }

    @Override
    public void periodic() {
        //Logger.recordOutput("Indexer/Tornado Velocity", tornado.getVelocity().getValueAsDouble());
        //Logger.recordOutput("Indexer/DustDevil Velocity", dustdevil.getVelocity().getValueAsDouble());
        //Logger.recordOutput("Indexer/Hotdog Velocity", hotdog.getVelocity().getValueAsDouble());
    }


    
}
