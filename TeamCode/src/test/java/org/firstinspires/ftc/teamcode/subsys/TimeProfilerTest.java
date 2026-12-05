package org.firstinspires.ftc.teamcode.subsys;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TimeProfilerTest {
    // If this fails: a stopped segment is missing from the report or formatted differently than telemetry expects
    @Test
    public void reportsOneLinePerSegmentInOrder() {
        TimeProfiler p = new TimeProfiler();
        p.start("read");
        p.stop();
        p.start("write");
        p.stop();
        String[] lines = p.getOutputAndReset().split("\n");
        assertEquals(2, lines.length);
        assertTrue(lines[0], lines[0].matches("read: [0-9.E-]+ms"));
        assertTrue(lines[1], lines[1].matches("write: [0-9.E-]+ms"));
    }

    // If this fails: starting a segment while one runs drops the running one
    @Test
    public void startingASegmentStopsTheRunningOne() {
        TimeProfiler p = new TimeProfiler();
        p.start("a");
        p.start("b");
        String out = p.getOutputAndReset();
        assertTrue(out, out.startsWith("a: "));
        assertTrue(out, out.contains("\nb: "));
    }

    // If this fails: a segment still running when the report is read is lost
    @Test
    public void reportStopsTheRunningSegment() {
        TimeProfiler p = new TimeProfiler();
        p.start("running");
        assertTrue(p.getOutputAndReset().startsWith("running: "));
    }

    // If this fails: old segments pile up and every report repeats them
    @Test
    public void reportClearsTheOutput() {
        TimeProfiler p = new TimeProfiler();
        p.start("a");
        p.stop();
        p.getOutputAndReset();
        assertEquals("", p.getOutputAndReset());
    }
}
