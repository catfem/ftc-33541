package org.firstinspires.ftc.teamcode.tuning;

/**
 * Puts one line of a log together without String.format, which is slow on the Control Hub: ShooterLog writes 53 values every loop.
 * The same text as "%.2f", except that -0.001 gives 0.00 and not -0.00.
 */
final class CsvLine {

    private static final long[] TENS = {1, 10, 100, 1000, 10000};

    private final StringBuilder line = new StringBuilder(512);

    CsvLine clear() {
        line.setLength(0);
        return this;
    }

    private void comma() { if (line.length() > 0) line.append(','); }

    /** @param decimals 0 to 4 */
    CsvLine add(double value, int decimals) {
        comma();
        if (Double.isNaN(value) || Math.abs(value) > 1e12) {
            line.append(Double.isNaN(value) ? "NaN" : value > 0 ? "Infinity" : "-Infinity");
            return this;
        }
        long all = Math.round(Math.abs(value) * TENS[decimals]), whole = all / TENS[decimals], rest = all % TENS[decimals];
        if (value < 0 && all != 0) line.append('-');
        line.append(whole);
        if (decimals == 0) return this;
        line.append('.');
        for (int d = decimals - 1; d > 0 && rest < TENS[d]; d--) line.append('0');
        line.append(rest);
        return this;
    }

    CsvLine add(int value) {
        comma();
        line.append(value);
        return this;
    }

    CsvLine add(boolean value) { return add(value ? 1 : 0); }

    CsvLine add(String text) {
        comma();
        line.append(text);
        return this;
    }

    @Override public String toString() { return line.toString(); }
}
