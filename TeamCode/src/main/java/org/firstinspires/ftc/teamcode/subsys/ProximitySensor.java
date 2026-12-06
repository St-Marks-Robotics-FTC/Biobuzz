package org.firstinspires.ftc.teamcode.subsys;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * A Pololu Digital Distance Sensor, 5cm (item 4050) on a hub digital port.
 *
 * <p>The output drives LOW while an object is within ~5 cm and HIGH otherwise. Digital inputs come from the Lynx
 * bulk read, so reading adds no extra hub command.
 */
public class ProximitySensor {
    private final DigitalChannel pin;

    /** @param name hardware map name of the digital port the sensor's OUT wire is on */
    public ProximitySensor(HardwareMap hw, String name) {
        pin = hw.get(DigitalChannel.class, name);
        pin.setMode(DigitalChannel.Mode.INPUT);
    }

    /** true if an object is within range right now */
    public boolean objectDetected() {
        return !pin.getState();
    }
}
