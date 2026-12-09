package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class PinpointLocalizerEx extends PinpointLocalizer {
    private GoBildaPinpointDriver driver;
    public PinpointLocalizerEx(HardwareMap hardwareMap, PinpointConfig config) {
        super(hardwareMap, config);
        driver = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        driver.resetPosAndIMU();
    }
    public GoBildaPinpointDriver.DeviceStatus status() {
        return driver.getDeviceStatus();
    }
    public boolean isAvailable() {
        return this.status() == GoBildaPinpointDriver.DeviceStatus.READY;
    }
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Pinpoint status", status());
        telemetry.addData("Pose", "X:%.1f in  Y:%.1f in  H:%.1f°", super.pose().x(), super.pose().y(), super.pose().heading());
    }
}
