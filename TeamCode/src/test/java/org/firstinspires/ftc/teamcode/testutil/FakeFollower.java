package org.firstinspires.ftc.teamcode.testutil;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;

import java.util.ArrayList;
import java.util.List;

/** A follower that records the paths it was told to follow and is busy until the test says otherwise; build with {@link #create()}. */
public class FakeFollower extends Follower {
    public List<Path> followed;
    public boolean busy;
    public int stopCalls;

    private FakeFollower() { super(null, null, null); } // never run: see Allocator

    public static FakeFollower create() {
        FakeFollower fake = Allocator.allocate(FakeFollower.class);
        fake.followed = new ArrayList<>();
        return fake;
    }

    @Override
    public void follow(Path path) {
        followed.add(path);
        busy = true;
    }

    @Override public boolean isBusy() { return busy; }

    @Override public void stop() { stopCalls++; busy = false; }
}
