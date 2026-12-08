package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utility.MathUtil;

/** Pinpoint + scurtaturi. Pedro tine heading-ul in RADIANI; headingDeg() e pt restul codului. */
public class PinpointLocalizerEx extends PinpointLocalizer {
    private final GoBildaPinpointDriver driver;

    public PinpointLocalizerEx(HardwareMap hardwareMap, PinpointConfig config) {
        super(hardwareMap, config);
        driver = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
    }

    public GoBildaPinpointDriver.DeviceStatus status() { return driver.getDeviceStatus(); }
    public boolean isAvailable() { return status() == GoBildaPinpointDriver.DeviceStatus.READY; }

    public double x() { return pose().x(); }
    public double y() { return pose().y(); }
    public double headingRad() { return MathUtil.wrapRad(pose().heading()); }
    public double headingDeg() { return Math.toDegrees(headingRad()); }
}