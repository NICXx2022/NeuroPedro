package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class MagneticDigitalSensor {
    DigitalChannel sensor;

    public MagneticDigitalSensor(HardwareMap hw, String sensorName) {
        this.sensor = hw.get(DigitalChannel.class, sensorName);
    }
    public boolean isSet() {
        return !sensor.getState();
        // magnetic sensor => false = magnet near
        //                    true = magnet far
        // so we invert the reading
    }
}
