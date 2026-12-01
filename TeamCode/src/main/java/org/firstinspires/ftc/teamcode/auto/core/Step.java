package org.firstinspires.ftc.teamcode.auto.core;

import java.util.List;

/**
 * One unit of an autonomous routine. Plain Java, no FTC types.
 * {@link #start()} runs once, then {@link #update()} runs each later loop until it returns true.
 * A step must reset all its state in {@code start()} because instances are reused.
 */
public interface Step {
    /** Static name; "" for anonymous composites. **/
    String label();

    /** Name of what is running right now, for telemetry. May allocate. **/
    default String activeName() {
        return label();
    }

    void start();

    /** @return true once finished; never called in the same loop as {@link #start()} **/
    boolean update();

    /** Asked right after {@link #start()}: true if start already finished the step, so update is skipped. **/
    default boolean completesOnStart() {
        return false;
    }

    /**
     * The route abandons this step while it is running (timeout, abort). Override to stop hardware it started.
     * Called at most once, only after {@link #start()} and never after the step finished; must be safe on idle hardware.
     * Composites forward it to whichever children are still running. Default: nothing to stop.
     */
    default void cancel() {}

    /** Appends this step's structure (every branch arm included) for the pre-match plan. **/
    default void describe(List<String> out, String indent) {
        out.add(indent + label());
    }
}
