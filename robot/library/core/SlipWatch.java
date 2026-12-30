package stealthyplot.core;

import stealthyplot.core.Model.*;

/**
 * Notices that the robot isn't where its wheels say it is. Wheels that spin against something still
 * count distance, so position alone can't show it.
 *
 * <p>With a gyro and motor torque: the motors push, but the robot doesn't speed up the way that push
 * should make it. That works on any path shape and also tells where it began. With a tag in view: the
 * wheels keep counting but the tag readings stay put. With neither: a tag that should be in view hasn't
 * been seen for a while. That is only a hint, since something may be blocking the camera.
 */
public final class SlipWatch {
    private static final double SMOOTH = 0.1, HOLD = 0.12;

    /** One tag reading, believed or not. */
    public record Look(double time, double x, double y) {}
    /** What was noticed. {@code at} is where it really is, or null when that isn't known. */
    public record Finding(XY at) {}

    private final Project p;
    /** Push that isn't turning into motion, in m/s², that counts as being held back. */
    private final double held;
    private double ex, ey, last = Double.NaN, since = Double.NaN, quietUntil, missing;
    private XY began;
    private Look anchor, latest;
    private double claimed;
    private int looks;
    private boolean guessed;

    public SlipWatch(Project p) {
        this.p = p;
        // Climbing a field bump costs about 2.5. Spinning wheels cost nearly all the grip there is.
        held = 0.45 * Math.min(p.robot().grip() * 9.81, 4 * p.robot().maxTorque() * p.robot().gearing() / p.robot().wheelRadius() / p.robot().mass());
    }

    /**
     * Call every loop.
     *
     * @param felt robot-relative m/s² without gravity, or null if there is no such gyro
     * @param push robot-relative m/s² the motor torque should be giving, or null if unknown
     * @param look the newest tag reading, or null if there never was one
     * @return null when all is well
     */
    public Finding update(double now, Start me, double[] felt, double[] push, Look look) {
        double dt = now - last;
        last = now;
        if (!(dt > 0 && dt < 0.2)) dt = 0;
        boolean feels = felt != null && push != null;
        double along = 0;
        if (feels) {
            double c = Math.cos(me.h()), s = Math.sin(me.h()), k = 1 - Math.exp(-dt / SMOOTH), dx = push[0] - felt[0], dy = push[1] - felt[1];
            ex += (dx * c - dy * s - ex) * k;
            ey += (dx * s + dy * c - ey) * k;
            along = me.speed() < 0.3 ? 0 : ex * Math.cos(me.dir()) + ey * Math.sin(me.dir());
        }
        if (along < 0.5 * held) began = null; else if (began == null) began = new XY(me.x(), me.y());
        if (along < held) since = Double.NaN; else if (Double.isNaN(since)) since = now;

        double wait = p.tuning().tagWait();
        if (look == null || now - look.time() < 0.3) missing = 0;
        else if (wait > 0 && expectsTag(me)) missing += dt;

        boolean parked = parked(now, me, look, dt);
        if (now < quietUntil || me.speed() < 0.3) return null;
        if (!Double.isNaN(since) && now - since > HOLD) return found(now, began);
        if (parked) return found(now, new XY(look.x(), look.y()));
        if (wait > 0 && missing > wait) {
            // If the push did turn into motion, something is blocking the camera and not the robot.
            if (feels && began != null) return found(now, began);
            if (!feels && !guessed) { guessed = true; return found(now, null); }
        }
        return null;
    }
    /** The wheels have claimed real distance, but the tag readings haven't moved. */
    private boolean parked(double now, Start me, Look look, double dt) {
        claimed += me.speed() * dt;
        if (look == null || look.equals(latest)) return false;
        boolean gap = latest == null || look.time() - latest.time() > 0.3;
        latest = look;
        double moved = anchor == null ? 0 : Math.hypot(look.x() - anchor.x(), look.y() - anchor.y());
        if (gap || anchor == null || moved > Math.max(0.2, 0.35 * claimed)) { anchor = look; claimed = 0; looks = 0; return false; }
        looks++;
        return looks >= 4 && claimed > 0.6 && look.time() - anchor.time() > 0.25;
    }
    private Finding found(double now, XY at) {
        ex = ey = missing = 0;
        since = Double.NaN;
        began = null;
        anchor = null;
        quietUntil = now + 0.8;
        return new Finding(at);
    }

    /** True when a camera should clearly have a tag in view from here. Leaves a margin on every limit. */
    boolean expectsTag(Start me) {
        double c = Math.cos(me.h()), s = Math.sin(me.h());
        for (Camera k : p.cameras()) {
            double x = me.x() + c * k.x() - s * k.y(), y = me.y() + s * k.x() + c * k.y();
            for (Tag t : p.tags()) {
                double dx = t.x() - x, dy = t.y() - y, d = Math.hypot(dx, dy), b = Math.atan2(dy, dx);
                if (d < 0.6 || d > 0.8 * Math.min(k.range(), p.tuning().tagRange())) continue;
                if (Math.abs(PathPlan.wrap(b - me.h() - k.yaw())) > 0.35 * k.fov()) continue;
                if (Math.abs(PathPlan.wrap(b + Math.PI - t.yaw())) > Math.toRadians(55)) continue;
                if (Walls.sees(x, y, t.x(), t.y(), p.field())) return true;
            }
        }
        return false;
    }
}
