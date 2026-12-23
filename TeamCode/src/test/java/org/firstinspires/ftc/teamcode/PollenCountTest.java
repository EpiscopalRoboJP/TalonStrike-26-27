package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class PollenCountTest {
    @Test
    public void frontBlockageNeedsTwoFramesCapturedAfterRetraction() {
        PollenCount count = new PollenCount(100);
        count.observe(110, new PollenCount.Sample(99, 1, 2));
        count.observe(120, new PollenCount.Sample(120, 1, 2));
        assertEquals(-1, count.frontPresence());
        count.observe(125, new PollenCount.Sample(120, 1, 2));
        assertEquals(-1, count.frontPresence());
        count.observe(130, new PollenCount.Sample(130, 1, 2));
        assertEquals(1, count.frontPresence());
        count.observe(140, new PollenCount.Sample(140, 0, 3));
        assertEquals(-1, count.frontPresence());
        assertEquals(3, count.observe(150, new PollenCount.Sample(150, 0, 3)));
        assertEquals(0, count.frontPresence());
        count.observe(160, null);
        assertEquals(-1, count.frontPresence());
    }

    @Test
    public void stableTotalCombinesFrontAndStorageAndCapsAtFour() {
        PollenCount count = new PollenCount(100);
        count.observe(110, new PollenCount.Sample(110, 1, 2));
        assertEquals(-1, count.stableTotal());
        count.observe(120, new PollenCount.Sample(120, 1, 2));
        assertEquals(3, count.stableTotal());
        count.observe(130, new PollenCount.Sample(130, 2, 2));
        assertEquals(-1, count.stableTotal());
        count.observe(140, new PollenCount.Sample(140, 2, 2));
        assertEquals(4, count.stableTotal());
        count.observe(150, new PollenCount.Sample(150, 3, 2));
        count.observe(160, new PollenCount.Sample(160, 3, 2));
        assertEquals(4, count.stableTotal());
        count.observe(170, null);
        assertEquals(-1, count.stableTotal());
    }
}
