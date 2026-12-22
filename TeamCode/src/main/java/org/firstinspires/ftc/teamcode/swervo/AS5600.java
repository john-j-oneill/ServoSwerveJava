package org.firstinspires.ftc.teamcode.swervo;

import com.qualcomm.robotcore.hardware.I2cAddr;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.annotations.I2cDeviceType;

/**
 * The AS5600 magnetic angle sensor over I2C (fixed address 0x36), for
 * checking a board and as an alternative to its analog output. Add it to the
 * configuration on an I2C bus as "AS5600 Magnetic Encoder".
 *
 * <p>Registers (datasheet): ZMCO 0x00 (times the settings were burned in),
 * CONF 0x07-08, STATUS 0x0B, RAW ANGLE 0x0C-0D, ANGLE 0x0E-0F, AGC 0x1A,
 * MAGNITUDE 0x1B-1C.
 */
@I2cDeviceType
@DeviceProperties(name = "AS5600 Magnetic Encoder", xmlTag = "AS5600",
        description = "AS5600 12-bit magnetic angle sensor (I2C 0x36)")
public class AS5600 extends I2cDeviceSynchDevice<I2cDeviceSynch> {

    public static final I2cAddr ADDRESS = I2cAddr.create7bit(0x36);

    private static final int ZMCO = 0x00;
    private static final int CONF = 0x07;
    private static final int STATUS = 0x0B;
    private static final int RAW_ANGLE = 0x0C;
    private static final int ANGLE = 0x0E;
    private static final int AGC = 0x1A;
    private static final int MAGNITUDE = 0x1B;

    public AS5600(I2cDeviceSynch deviceClient, boolean deviceClientIsOwned) {
        super(deviceClient, deviceClientIsOwned);
        this.deviceClient.setI2cAddress(ADDRESS);
        super.registerArmingStateCallback(false);
        this.deviceClient.engage();
    }

    @Override
    protected synchronized boolean doInitialize() {
        return true;
    }

    @Override
    public Manufacturer getManufacturer() {
        return Manufacturer.Other;
    }

    @Override
    public String getDeviceName() {
        return "AS5600 Magnetic Encoder";
    }

    private int read8(int reg) {
        return deviceClient.read8(reg) & 0xFF;
    }

    private int read16(int reg, int highMask) {
        byte[] b = deviceClient.read(reg, 2);
        return ((b[0] & highMask) << 8) | (b[1] & 0xFF);
    }

    /** One reading: the status and the raw angle, read together. */
    public static final class Reading {
        public final int status;
        public final int raw;
        /** Automatic gain (0 to 128 at 3.3 V: high means a weak field) and the field's magnitude. */
        public final int agc;
        public final int magnitude;

        Reading(int status, int raw, int agc, int magnitude) {
            this.status = status;
            this.raw = raw;
            this.agc = agc;
            this.magnitude = magnitude;
        }

        /**
         * A real reading: the chip always sets one of its magnet bits (detected, too weak or too strong), so a
         * status with none of them is a failed read (a bad wire reads all zeros).
         */
        public boolean ok() {
            return (status & 0x38) != 0;
        }

        /** The chip is happy with the magnet's field (not too weak, not too strong). */
        public boolean fieldGood() {
            return magnetDetected(status) && !magnetTooWeak(status) && !magnetTooStrong(status);
        }

        public double degrees() {
            return raw * 360.0 / 4096.0;
        }
    }

    /** STATUS through MAGNITUDE (0x0B to 0x1C) in one read: status, raw angle, AGC and magnitude together. */
    public Reading read() {
        byte[] b = deviceClient.read(STATUS, MAGNITUDE + 2 - STATUS);
        return new Reading(b[0] & 0xFF, ((b[1] & 0x0F) << 8) | (b[2] & 0xFF), b[AGC - STATUS] & 0xFF,
                ((b[MAGNITUDE - STATUS] & 0x0F) << 8) | (b[MAGNITUDE + 1 - STATUS] & 0xFF));
    }

    /** 0 to 4095 over a turn, before the zero and range settings. */
    public int rawAngle() {
        return read16(RAW_ANGLE, 0x0F);
    }

    /** 0 to 4095, after the zero and range settings (and its own filter). */
    public int angle() {
        return read16(ANGLE, 0x0F);
    }

    /** The raw angle in degrees, 0 up to 360. */
    public double rawDegrees() {
        return rawAngle() * 360.0 / 4096.0;
    }

    public int status() {
        return read8(STATUS);
    }

    public static boolean magnetDetected(int status) {
        return (status & 0x20) != 0;
    }

    public static boolean magnetTooWeak(int status) {
        return (status & 0x10) != 0;
    }

    public static boolean magnetTooStrong(int status) {
        return (status & 0x08) != 0;
    }

    /** Automatic gain: 0 to 255 at 5 V, 0 to 128 at 3.3 V; mid-range is the magnet's sweet spot. */
    public int agc() {
        return read8(AGC);
    }

    /** The field's strength (CORDIC magnitude). */
    public int magnitude() {
        return read16(MAGNITUDE, 0x0F);
    }

    /** The configuration register (14 bits). */
    public int conf() {
        return read16(CONF, 0x3F);
    }

    /** How many times ZPOS/MPOS were burned in (0 to 3). */
    public int burnCount() {
        return read8(ZMCO) & 0x03;
    }

    /** What the OUT pin is set to give. */
    public static String outputMode(int conf) {
        switch ((conf >> 4) & 0x03) {
            case 0: return "analog, full range (0 to 100% of supply)";
            case 1: return "analog, reduced range (10 to 90% of supply)";
            case 2: return "PWM";
            default: return "reserved (unknown)";
        }
    }
}
