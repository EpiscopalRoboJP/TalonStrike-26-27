package org.firstinspires.ftc.teamcode;

/** Requires two distinct, recent camera frames with the same count. */
final class PollenCount {
    static final int CAPACITY = 4;
    private static final long FRESH_NANOS = 500_000_000L;

    static final class Sample {
        final long timestamp;
        final int front;
        final int storage;

        Sample(long timestamp, int front, int storage) {
            this.timestamp = timestamp;
            this.front = front;
            this.storage = storage;
        }

        boolean fresh(long now) {
            return timestamp > 0 && timestamp <= now && now - timestamp < FRESH_NANOS;
        }
    }

    private long previousTime;
    private int previous = -1;
    private int stable = -1;
    private int previousFront = -1;
    private int stableFront = -1;

    PollenCount(long after) {
        previousTime = after;
    }

    int observe(long now, Sample sample) {
        if (sample == null || !sample.fresh(now) || sample.storage > CAPACITY) {
            previous = -1;
            stable = -1;
            previousFront = -1;
            stableFront = -1;
        } else if (sample.timestamp > previousTime) {
            boolean consecutive = sample.timestamp - previousTime < FRESH_NANOS;
            int front = sample.front > 0 ? 1 : 0;
            stable = consecutive && sample.storage == previous ? sample.storage : -1;
            stableFront = consecutive && front == previousFront ? front : -1;
            previous = sample.storage;
            previousFront = front;
            previousTime = sample.timestamp;
        }
        return stable;
    }

    int frontPresence() {
        return stableFront;
    }
}
