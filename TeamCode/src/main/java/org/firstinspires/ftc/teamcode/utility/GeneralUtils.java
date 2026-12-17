package org.firstinspires.ftc.teamcode.utility;

public class GeneralUtils {
    static final int HEADER_SIZE = 30;
    public static String makeHeader(String title) {
        if (title.length() >= HEADER_SIZE) {
            return title;
        } else {
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < (HEADER_SIZE - title.length() - 2) / 2; i++)
                sb.append('=');
            sb.append(' ');
            sb.append(title);
            sb.append(' ');
            while (sb.length() < HEADER_SIZE)
                sb.append('=');
            return sb.toString();
        }
    }
}
