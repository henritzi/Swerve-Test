package frc.Java_Is_AllMight.Sensors;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DigitalOutput;
import edu.wpi.first.wpilibj.Timer;

public class UltrasonicSensor {
    private static final double SOUND_VELOCITY_CM_PER_SECOND = 34300.0; //Velocidadae do Som em CM/s 
    private static final double TIMEOUT_SEC = 0.05; //Timeouts utilizados nos métodos (SEGUNDOS) 
    private static final double TRIGGER_SEC = 0.00001; // Timer do Trigger (SEGUNDOS)
    
    private final DigitalOutput trigger; // Botão
    private final DigitalInput echo; // Resposta
    private final Timer timer; // Tempo

    public UltrasonicSensor(int triggerPort, int echoPort) {
        this.trigger = new DigitalOutput(triggerPort);
        this.echo = new DigitalInput(echoPort);
        this.timer = new Timer();
    }
    
    public double getDistance(){
        sendTriggerPulse();
        double pulseDuration = measureEchoPulse();
        if(pulseDuration < 0){
            return -1;
        }
        return convertTimeToDistance(pulseDuration);
    }
    
    private void sendTriggerPulse(){
        trigger.set(true);
        Timer.delay(TRIGGER_SEC);
        trigger.set(false);
    }

    private double measureEchoPulse(){
        timer.reset();
        timer.start();
        
        while(!echo.get()){
            if(timer.get() > TIMEOUT_SEC){
                return -1;
            }
        }

        timer.reset();
        while(echo.get()){
            if(timer.get() > TIMEOUT_SEC){
                return -1;
            }
        }

        return timer.get();
    }

    private double convertTimeToDistance(double pulseDuration){
        return (pulseDuration * SOUND_VELOCITY_CM_PER_SECOND) / 2.0;
    }
}