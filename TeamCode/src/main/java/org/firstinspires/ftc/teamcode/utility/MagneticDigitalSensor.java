package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class MagneticDigitalSensor {
    private final DigitalChannel sensor;

    public MagneticDigitalSensor(HardwareMap hw, String sensorName) {
        sensor = hw.get(DigitalChannel.class, sensorName);
        sensor.setMode(DigitalChannel.Mode.INPUT);
    }

    /** true = magnet aproape. Senzorul e active-low (false = magnet), deci inversam. */
    public boolean isSet() {
        return !sensor.getState();
    }
}