package org.firstinspires.ftc.teamcode.subsys;

import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.List;

/** Throwaway parity harness: Java VisionFix vs Python physics_fix reference rows. Not shipped. */
public class Harness {
    static void check(boolean c, String m) {
        if (!c) throw new AssertionError(m);
    }

    public static void main(String[] a) throws Exception {
        List<String> L = Files.readAllLines(Paths.get("hparity/ref.csv"));
        VisionFix.Config c = new VisionFix.Config(72, 43.95, 0, Math.toRadians(-0.82), 1, 0, 0, -2.486, 2.451);
        double mx = 0, my = 0, mh = 0, mt = 0, mz = 0;
        for (int i = 1; i < L.size(); i++) {
            String[] s = L.get(i).split(",");
            double[] v = new double[s.length];
            for (int k = 0; k < s.length; k++) v[k] = Double.parseDouble(s[k]);
            VisionFix.Result r = VisionFix.fix(c, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
            mx = Math.max(mx, Math.abs(r.x - v[8]));
            my = Math.max(my, Math.abs(r.y - v[9]));
            mh = Math.max(mh, Math.abs(VisionFix.normalize(r.heading - v[10])));
            mt = Math.max(mt, Math.abs(r.tilt - v[11]));
            mz = Math.max(mz, Math.abs(r.zCheck - v[12]));
        }
        System.out.printf("n=%d max|dx|=%.2e dy=%.2e dh=%.2e dt=%.2e dz=%.2e%n", L.size() - 1, mx, my, mh, mt, mz);
        check(mx < 1e-6 && my < 1e-6 && mh < 1e-9 && mt < 1e-9 && mz < 1e-6, "parity");
        HeadingHistory h = new HeadingHistory(100);
        boolean threw = false;
        try {
            h.at(0);
        } catch (IllegalStateException e) {
            threw = true;
        }
        check(threw, "empty at");
        h.record(0, 3.0);
        h.record(100, -3.0);
        double mid = h.at(50);
        check(Math.abs(Math.abs(mid) - Math.PI) < 1e-9, "seam interp " + mid);
        h.record(100, 1.0);
        check(h.at(100) == 1.0, "same-time replaces");
        check(h.at(-50) == 3.0, "clamp old");
        check(h.at(999) == 1.0, "clamp new");
        threw = false;
        try {
            h.record(99, 0);
        } catch (IllegalArgumentException e) {
            threw = true;
        }
        check(threw, "backwards");
        h.record(150, 2.0);
        h.record(300, 2.5); // window=100: 0 and 100 dropped except newest older sample
        check(Math.abs(h.at(225) - 2.25) < 1e-9, "interp in kept span");
        check(h.at(0) == 2.0, "old data trimmed -> clamps to oldest kept (150)");
        threw = false;
        try {
            new HeadingHistory(0);
        } catch (IllegalArgumentException e) {
            threw = true;
        }
        check(threw, "retention");
        System.out.println("history ok");
    }
}
