package org.firstinspires.ftc.teamcode.opmodes.auto.modular;

public final class TwoTipPlan {
    public enum Hive { CLOSE, FAR }
    public enum Mode {
        SOLO("Solo: both hives"),
        PARTNER_CLOSE("Partner: close hive only"),
        PARTNER_FAR("Partner: far hive only");
        private final String label;
        Mode(String label) { this.label = label; }
        public boolean isPartner() { return this != SOLO; }
        public Hive firstHive(Hive startSide) {
            return this == PARTNER_CLOSE ? Hive.CLOSE : this == PARTNER_FAR ? Hive.FAR : startSide;
        }
        @Override public String toString() { return label; }
    }
    public enum Pickup {
        GARDEN("Garden"),
        FAR_FLOWER("Flower (46.83, 137.89)"),
        SIDE_FLOWER("Flower (2.35, 46.08)");
        private final String label;
        Pickup(String label) { this.label = label; }
        @Override public String toString() { return label; }
    }

    private static final int MAX_ATTEMPTS_PER_HIVE = 4;
    private final int[] attempts = new int[2];
    private final boolean[] tipped = new boolean[2];

    public void record(Hive hive, boolean likelyTipped) {
        attempts[hive.ordinal()]++;
        tipped[hive.ordinal()] |= likelyTipped;
    }

    public void markTipped(Hive hive) {
        tipped[hive.ordinal()] = true;
    }

    public Hive next(Hive current) {
        return next(current, Mode.SOLO);
    }

    public Hive next(Hive current, Mode mode) {
        if (mode.isPartner()) {
            Hive selected = mode.firstHive(current);
            return available(selected) ? selected : null;
        }
        if (!tipped[current.ordinal()]) return available(current) ? current : null;
        Hive other = current == Hive.CLOSE ? Hive.FAR : Hive.CLOSE;
        return available(other) ? other : null;
    }

    private boolean available(Hive hive) {
        return !tipped[hive.ordinal()] && attempts[hive.ordinal()] < MAX_ATTEMPTS_PER_HIVE;
    }

    public String summary() {
        return "Close " + attempts[0] + (tipped[0] ? " tipped" : " unconfirmed")
                + " / Far " + attempts[1] + (tipped[1] ? " tipped" : " unconfirmed");
    }

    public String shotCounts() {
        return "Close " + attempts[Hive.CLOSE.ordinal()] + " / Far " + attempts[Hive.FAR.ordinal()];
    }
}
