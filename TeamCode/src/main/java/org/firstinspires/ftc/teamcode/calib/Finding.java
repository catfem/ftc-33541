package org.firstinspires.ftc.teamcode.calib;

import java.util.EnumMap;
import java.util.Map;

/** One line of the result: numbers that belong together, before and now. Only what is `take`n gets saved. */
public final class Finding {

    public final String name;
    /** Why it is not offered, or what to know about it; "" = nothing. */
    public String note = "";
    final Map<Item, Double> values = new EnumMap<>(Item.class);
    /** It is different enough from before to be saved; a person can leave it out. */
    boolean take = false;

    Finding(String name) { this.name = name; }

    Finding put(Item item, double value) {
        values.put(item, value);
        return this;
    }

    /** Offered if it is really different, and all its numbers can be right. */
    Finding offer(boolean different) {
        for (Map.Entry<Item, Double> e : values.entrySet()) if (!e.getKey().isBelievable(e.getValue())) {
            values.clear();
            note = e.getKey().label + " " + e.getKey().say(e.getValue()) + ": can't be right, not used";
            return this;
        }
        take = different && !values.isEmpty();
        if (!different && note.isEmpty()) note = "as before";
        return this;
    }

    public boolean isTaken() { return take; }

    /** "Pod scale: Pod counts per mm 19.894 -> 20.310" */
    @Override public String toString() {
        StringBuilder s = new StringBuilder(name).append(": ");
        int n = 0;
        for (Map.Entry<Item, Double> e : values.entrySet()) {
            Item i = e.getKey();
            String was = i.say(i.get()), is = i.say(e.getValue());
            s.append(n++ == 0 ? "" : ", ").append(i.label).append(' ').append(was.equals(is) ? is : was + " -> " + is);
        }
        if (!note.isEmpty()) s.append(n == 0 ? "" : "  (").append(note).append(n == 0 ? "" : ")");
        return s.toString();
    }
}
