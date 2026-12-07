package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class PinpointLocalizerEx extends PinpointLocalizer {
    private GoBildaPinpointDriver driver;
    public PinpointLocalizerEx(HardwareMap hardwareMap, PinpointConfig config) {
        super(hardwareMap, config);
        driver = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
    }
    public GoBildaPinpointDriver.DeviceStatus status() {
        return driver.getDeviceStatus();
    }
    public boolean isAvailable() {
        return this.status() == GoBildaPinpointDriver.DeviceStatus.READY;
    }
}
