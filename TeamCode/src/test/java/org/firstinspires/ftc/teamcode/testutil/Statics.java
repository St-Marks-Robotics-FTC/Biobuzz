package org.firstinspires.ftc.teamcode.testutil;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

/** Saves the public static tunables of some classes so a test can change them and put them back in {@code @After}. */
public final class Statics {
    private final List<Field> fields = new ArrayList<>();
    private final List<Object> values = new ArrayList<>();

    private Statics() {}

    /** snapshots every public, non-final static field of the given classes */
    public static Statics snapshot(Class<?>... classes) {
        Statics s = new Statics();
        try {
            for (Class<?> c : classes) {
                for (Field f : c.getDeclaredFields()) {
                    int m = f.getModifiers();
                    if (Modifier.isPublic(m) && Modifier.isStatic(m) && !Modifier.isFinal(m)) {
                        s.fields.add(f);
                        s.values.add(f.get(null));
                    }
                }
            }
        } catch (IllegalAccessException e) {
            throw new AssertionError(e);
        }
        return s;
    }

    public void restore() {
        try {
            for (int i = 0; i < fields.size(); i++) fields.get(i).set(null, values.get(i));
        } catch (IllegalAccessException e) {
            throw new AssertionError(e);
        }
    }
}
