package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.IOException;
import java.util.Locale;

/**
 * Numbered slots for recorded autos, saved on the hub in
 * {@code /sdcard/FIRST/swerve_autos/slot1.csv} and so on.
 */
public final class AutoStorage {

    public static final int SLOTS = 5;

    private AutoStorage() {
    }

    public static File folder() {
        return new File(AppUtil.FIRST_FOLDER, "swerve_autos");
    }

    public static File file(int slot) {
        return new File(folder(), "slot" + slot + ".csv");
    }

    /** The recording in a slot, or null if the slot is empty or unreadable. */
    public static Recording load(int slot) {
        File f = file(slot);
        if (!f.exists()) {
            return null;
        }
        try {
            return Recording.fromCsv(ReadWriteFile.readFileOrThrow(f));
        } catch (IOException | RuntimeException e) {
            return null;
        }
    }

    public static void save(int slot, Recording recording) throws IOException {
        File dir = folder();
        if (!dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("couldn't create " + dir.getPath());
        }
        ReadWriteFile.writeFileOrThrow(file(slot), recording.toCsv());
    }

    /** One line describing what's in a slot. Reads the file, so don't call it every loop. */
    public static String describe(int slot) {
        return describe(slot, load(slot));
    }

    /** One line describing a slot, given what load() returned for it. */
    public static String describe(int slot, Recording r) {
        if (r == null) {
            return file(slot).exists() ? "Slot " + slot + ": can't be read" : "Slot " + slot + ": empty";
        }
        return String.format(Locale.US, "Slot %d: %.1f s recorded", slot, r.duration());
    }

    /** Moves to the next or previous slot, wrapping round. */
    public static int step(int slot, int by) {
        return ((slot - 1 + by) % SLOTS + SLOTS) % SLOTS + 1;
    }
}
