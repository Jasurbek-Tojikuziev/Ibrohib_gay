package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.OpModes.auto.AutoBase;
import org.firstinspires.ftc.teamcode.SubSystems.FieldConstants;

/**
 * BLUE auto (variant 2) — mirror of {@link RedAutoSmooth2} across the field center
 * (x → 144−x, y unchanged, heading → 180−heading). Same logic, timings and shot sequence;
 * only positions and path headings are mirrored. Turret is aimed automatically from the BLUE
 * goal by AutoBase, so no turret angles are mirrored here.
 *
 *   Shot 1 (preload): fired WHILE MOVING on path1 with motion-compensated velocity (updateWithMotion),
 *                     as soon as the flywheel reaches PRELOAD_SPEED_FRAC (90%) of that target.
 *   Shot 2:  path3 end      (49.539, 85.593)
 *   Shot 3:  gateBack1 end  (55.967, 80.465)
 *   Shots 4-7+: gate cycles. Each: gateLine → gateIntake (push into gate, stall-detect +
 *              dwell to collect) → gateReturn → shoot at (55.967, 80.664). Cycles reuse the
 *              same gate paths.
 *
 * Intake ON (collect):  path2 (between 1 & 2), path5 (between 4 & 5),
 *                       gateIntake + the gate back-out each cycle (stays on until the next gateLine).
 * Intake pre-start:     within INTAKE_LEAD_DIST of every shoot so they fire instantly.
 */
@Autonomous(name = "Blue AutoSmooth 2", group = "Autonomous", preselectTeleOp = "BLUE Alliance TeleOp SERVO")
public class BlueAutoSmooth2 extends AutoBase {

    private PathChain path1, path2, path3, path45,
                      gateBack1, gateLineIntake, gateReturn;

    private static final double SHOOT_DWELL = 0.3;        // min hold at shots 2/3/4 (+ waits for shot done)
    private static final double INTAKE_LEAD_DIST = 10.0;  // start intake this far before a shoot
    // Position-based arrival for CHAIN endings — h.pathDone() can't be used on a multi-segment chain
    // (getCurrentTValue is per-segment, so it fires at segment 1's end). Fire/advance within this of the target.
    private static final double SHOOT_ARRIVE_DIST = 4.0;

    // "Blend" a corner: advance to the next path at this T-value (not 95%) with holdEnd=false, so the
    // robot slows into the corner but never fully stops, then rolls on. Lower = faster/more overshoot,
    // higher = slower/closer to a stop. Dashboard-tunable.
    public static double BLEND_T = 0.85;

    // Gate intake anti-stuck: driving into the gate stalls the robot (it can't reach the endpoint),
    // so advance on a velocity stall (or a hard timeout) instead of pathDone(), then dwell to collect.
    private static final double GATE_STALL_VEL     = 4.0;   // in/s — "stalled/arrived at the gate"
    private static final double GATE_REGION_DIST   = 12.0;  // only stall-check within this of the gate
    private static final double GATE_PUSH_MAX_TIME = 3.0;   // hard timeout fallback
    private static final double GATE_DWELL         = 1.5;   // wait at the gate to collect
    private static final double GATE_BACK_INTAKE   = 0.5;   // run intake only this long into the gate-back (return)

    // Gate push point (unreachable) — the FSM detects arrival here by stall (all cycles reuse it).
    private static final double GATE_X = 12.000, GATE_Y = 61.5;
    // gateLine→gateIntake junction — intake turns on here (a merged chain has no "segment 1 done" event).
    private static final double GATE_JUNCTION_X = 20.6, GATE_JUNCTION_Y = 70.0;

    private static final double SHOOT2_X = 49.539, SHOOT2_Y = 86.593;  // path3 end
    private static final double SHOOT3_X = 55.967, SHOOT3_Y = 80.465;  // gateBack1 end
    private static final double SHOOT4_X = 55.967, SHOOT4_Y = 80.664;  // gateReturn end

    // Fire the preloads once the flywheel reaches this FRACTION of the (motion-compensated) target
    // velocity. The preload uses shoot-while-moving — no fixed pre-spin distance. Dashboard-tunable.
    public static double PRELOAD_SPEED_FRAC = 0.90;

    // Preload shoot pose — the turret pre-aims here at start so the servo is already settled by
    // the time the robot arrives (path1 endpoint / heading). Mirror of the red preload pose.
    private static final Pose PRELOAD_SHOOT_POSE = new Pose(51.917, 87.502, Math.toRadians(111));

    private static final double COLLECT_INTAKE_TIME = 0.5; // run intake this long at the start of path3 / path5

    private boolean preloadStarted = false;
    private boolean preloadsDone   = false;

    @Override protected boolean isRedAlliance() { return false; }
    @Override protected Pose getStartPose() { return new Pose(33.427, 135.270, Math.toRadians(90)); }

    /** Motion-compensated shooting (shoot-while-moving) the whole auto, including the preloads. */
    @Override
    protected void updateShooter() {
        shooter.updateWithMotion();
    }

    @Override
    protected void onStart() {
        // Motion comp measures distance to the shooter's goal — set it to the TAG so the
        // tag-calibrated velocity/hood formulas get the correct distance.
        Pose tag = FieldConstants.getTag(isRedAlliance());
        shooter.setGoal(tag.getX(), tag.getY());
        // Pre-aim the turret to the preload shoot pose from the start so it settles during path1
        // instead of lagging behind a live-tracked goal. Released once the preload fires.
        turretHoldAngleDeg = aimAngleForPose(PRELOAD_SHOOT_POSE);
    }

    @Override
    protected void buildPaths() {
        // Clearance move first: pull 10" straight off the wall in −Y (X held at 33.427) while rotating
        // 90° → 125°, so a rotating corner never catches the wall. Then drive straight to the shoot point
        // at a constant 111°. Two segments, one chain.
        path1 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(33.427, 135.270), new Pose(33.427, 130.270)))
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(125))
                .addPath(new BezierLine(new Pose(33.427, 12.270), new Pose(51.917, 87.502)))
                .setConstantHeadingInterpolation(Math.toRadians(111))
                .build();

        path2 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(51.917, 87.502), new Pose(18.402, 87.627)))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        path3 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(18.402, 87.627), new Pose(49.539, 87.593)))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        // Path4 + Path5 + a short move to (19, 68) — ALL chained. Final endpoint (19, 68) brakes/holds
        // for a 0.6s wait (case 6) before gateBack1.
        path45 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(49.539, 87.593), new Pose(52.116, 68.133)))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .addPath(new BezierLine(new Pose(49.116, 64.133), new Pose(32.772, 64.237)))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .addPath(new BezierLine(new Pose(21.772, 64.237), new Pose(19, 68)))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        // Gateback1 — approach to shoot 3 (starts from path45's new endpoint 19, 68).
        gateBack1 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(19, 68), new Pose(55.967, 80.465)))
                .setLinearHeadingInterpolation(Math.toRadians(208), Math.toRadians(208))
                .build();

        // Gateline + Gateintake as ONE chain → no stop at the (20.6, 70) junction (curve start moved
        // to the junction for chain continuity). Ends INSIDE the gate (unreachable) → the FSM ends it
        // by stall-detection, never pathDone().
        gateLineIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(58.967, 80.465), new Pose(39, 74)))
                .setLinearHeadingInterpolation(Math.toRadians(194), Math.toRadians(194))
                .addPath(new BezierCurve(new Pose(24, 70), new Pose(20.4, 66.4), new Pose(12.5, 62)))
                .setLinearHeadingInterpolation(Math.toRadians(153), Math.toRadians(153))
                .build();

        // Gateintakeback + Gateback2 as ONE continuous chain → no stop at the junction.
        gateReturn = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(13, 61), new Pose(18, 63)))
                .setLinearHeadingInterpolation(Math.toRadians(208), Math.toRadians(208))
                .addPath(new BezierLine(new Pose(18, 63), new Pose(58.967, 80.664)))
                .setLinearHeadingInterpolation(Math.toRadians(208), Math.toRadians(208))
                .build();
    }

    @Override
    protected void autonomousPathUpdate() {
        switch (pathState) {

            // ── Path1 + fire 3 preloads WHILE MOVING → SHOOT 1 ──────────────────
            case 0:
                follower.followPath(path1, true);
                setPathState(1);
                break;

            case 1:
                // Fire the preloads once the flywheel is at PRELOAD_SPEED_FRAC (90%) of the motion-comp target.
                if (!preloadStarted && shooter.isIdle()
                        && shooter.getCurrentVelocity() >= shooter.getTargetVelocity() * PRELOAD_SPEED_FRAC) {
                    shooter.startShoot();
                    preloadStarted = true;
                }
                if (preloadStarted && shooter.isIdle()) preloadsDone = true;
                // path1 is now a 2-segment chain, so h.pathDone() (per-segment T) would fire at the
                // clearance segment's end. Advance by POSITION at the real path1 endpoint instead.
                if (preloadsDone && distTo(51.917, 87.502) < SHOOT_ARRIVE_DIST) {
                    turretHoldAngleDeg = null;                    // preload done → resume live turret tracking
                    intake.on();                                  // collect on path2
                    follower.followPath(path2, false);           // don't hold — blend into path3
                    setPathState(2);
                }
                break;

            case 2: // path2 → path3 BLENDED (slow through, no full stop). NOTE: reversal — may overshoot; tune BLEND_T
                if (pathAt(BLEND_T)) { intake.off(); follower.followPath(path3, true); setPathState(3); }
                break;

            case 3:
                if (!h.timePassed(COLLECT_INTAKE_TIME)) intake.on();                 // intake 0.5s at path3 start
                else if (distTo(SHOOT2_X, SHOOT2_Y) < INTAKE_LEAD_DIST) intake.on();  // pre-start near shoot
                else intake.off();
                if (h.pathDone(0)) { shooter.startShoot(); setPathState(4); }
                break;

            case 4: // shoot 2 hold → path45 (path4+path5+move to 19,68 chained); HOLD at end for the 0.6s wait
                if (shotDone()) { intake.off(); follower.followPath(path45, true); setPathState(5); }
                break;

            // ── Path45 (path4+path5+move to 19,68) → wait 0.6s → Gateback1 → SHOOT 3 ──
            case 5:
                if (distTo(49.116, 64.133) < INTAKE_LEAD_DIST) intake.on(); // collect the WHOLE path5 half
                // path45 is a 3-segment chain; h.pathDone() is per-segment, so advance by POSITION at
                // its final endpoint (19, 68) instead.
                if (distTo(19, 68) < SHOOT_ARRIVE_DIST) { intake.off(); setPathState(6); }
                break;

            case 6: // wait 0.6s at (19, 68), then go to gateBack1
                if (h.timePassed(0.6)) { follower.followPath(gateBack1, true); setPathState(7); }
                break;

            case 7:
                if (!h.timePassed(COLLECT_INTAKE_TIME)) intake.on();                 // intake 0.5s at gateBack1 (path6) start
                else if (distTo(SHOOT3_X, SHOOT3_Y) < INTAKE_LEAD_DIST) intake.on();  // pre-start near shoot
                else intake.off();
                if (h.pathDone(0)) { shooter.startShoot(); setPathState(8); }
                break;

            // ── gate cycles → SHOOTS 4, 5, 6, 7 ─────────────────────────────────

            case 8: // shoot 3 hold → start gate cycle 1
                if (shotDone()) { intake.off(); follower.followPath(gateLineIntake, true); setPathState(9); }
                break;

            // ── Gate cycle 1 → SHOOT 4 ──────────────────────────────────────────
            case 9: // gateLineIntake: intake on at junction; end by STALL (gate unreachable), not pathDone
                if (distTo(GATE_JUNCTION_X, GATE_JUNCTION_Y) < INTAKE_LEAD_DIST) intake.on();
                if (gateArrived()) setPathState(11);
                break;
            case 11: // dwell to collect → return (intake stays ON through the back-out)
                if (h.timePassed(GATE_DWELL)) { follower.followPath(gateReturn, true); setPathState(12); }
                break;
            case 12:
                if (h.timePassed(GATE_BACK_INTAKE)) intake.off();              // intake only 0.5s into gate-back
                if (distTo(SHOOT4_X, SHOOT4_Y) < INTAKE_LEAD_DIST) intake.on(); // pre-start near shoot
                if (distTo(SHOOT4_X, SHOOT4_Y) < SHOOT_ARRIVE_DIST) { shooter.startShoot(); setPathState(13); }
                break;
            case 13: // shoot 4 hold → start gate cycle 2
                if (shotDone()) { intake.off(); follower.followPath(gateLineIntake, true); setPathState(14); }
                break;

            // ── Gate cycle 2 → SHOOT 5 ──────────────────────────────────────────
            case 14:
                if (distTo(GATE_JUNCTION_X, GATE_JUNCTION_Y) < INTAKE_LEAD_DIST) intake.on();
                if (gateArrived()) setPathState(16);
                break;
            case 16:
                if (h.timePassed(GATE_DWELL)) { follower.followPath(gateReturn, true); setPathState(17); }
                break;
            case 17:
                if (h.timePassed(GATE_BACK_INTAKE)) intake.off();
                if (distTo(SHOOT4_X, SHOOT4_Y) < INTAKE_LEAD_DIST) intake.on();
                if (distTo(SHOOT4_X, SHOOT4_Y) < SHOOT_ARRIVE_DIST) { shooter.startShoot(); setPathState(18); }
                break;
            case 18: // shoot 5 hold → start gate cycle 3
                if (shotDone()) { intake.off(); follower.followPath(gateLineIntake, true); setPathState(19); }
                break;

            // ── Gate cycle 3 → SHOOT 6 ──────────────────────────────────────────
            case 19:
                if (distTo(GATE_JUNCTION_X, GATE_JUNCTION_Y) < INTAKE_LEAD_DIST) intake.on();
                if (gateArrived()) setPathState(21);
                break;
            case 21:
                if (h.timePassed(GATE_DWELL)) { follower.followPath(gateReturn, true); setPathState(22); }
                break;
            case 22:
                if (h.timePassed(GATE_BACK_INTAKE)) intake.off();
                if (distTo(SHOOT4_X, SHOOT4_Y) < INTAKE_LEAD_DIST) intake.on();
                if (distTo(SHOOT4_X, SHOOT4_Y) < SHOOT_ARRIVE_DIST) { shooter.startShoot(); setPathState(23); }
                break;
            case 23: // shoot 6 hold → start gate cycle 4
                if (shotDone()) { intake.off(); follower.followPath(gateLineIntake, true); setPathState(24); }
                break;

            // ── Gate cycle 4 → SHOOT 7 ──────────────────────────────────────────
            case 24:
                if (distTo(GATE_JUNCTION_X, GATE_JUNCTION_Y) < INTAKE_LEAD_DIST) intake.on();
                if (gateArrived()) setPathState(26);
                break;
            case 26:
                if (h.timePassed(GATE_DWELL)) { follower.followPath(gateReturn, true); setPathState(27); }
                break;
            case 27:
                if (h.timePassed(GATE_BACK_INTAKE)) intake.off();
                if (distTo(SHOOT4_X, SHOOT4_Y) < INTAKE_LEAD_DIST) intake.on();
                if (distTo(SHOOT4_X, SHOOT4_Y) < SHOOT_ARRIVE_DIST) { shooter.startShoot(); setPathState(28); }
                break;
            case 28: // shoot 7 hold → start gate cycle 5
                if (shotDone()) { intake.off(); follower.followPath(gateLineIntake, true); setPathState(29); }
                break;

            // ── Gate cycle 5 → SHOOT 8 ──────────────────────────────────────────
            case 29:
                if (distTo(GATE_JUNCTION_X, GATE_JUNCTION_Y) < INTAKE_LEAD_DIST) intake.on();
                if (gateArrived()) setPathState(31);
                break;
            case 31:
                if (h.timePassed(GATE_DWELL)) { follower.followPath(gateReturn, true); setPathState(32); }
                break;
            case 32:
                if (h.timePassed(GATE_BACK_INTAKE)) intake.off();
                if (distTo(SHOOT4_X, SHOOT4_Y) < INTAKE_LEAD_DIST) intake.on();
                if (distTo(SHOOT4_X, SHOOT4_Y) < SHOOT_ARRIVE_DIST) { shooter.startShoot(); setPathState(33); }
                break;
            case 33: // shoot 8 hold → stop
                if (shotDone()) { intake.off(); setPathState(-1); }
                break;

            default:
                break;
        }
    }

    /** Shoot hold: at least SHOOT_DWELL elapsed AND the FSM finished feeding (no clipped ball). */
    private boolean shotDone() {
        return h.timePassed(SHOOT_DWELL) && shooter.isIdle();
    }

    /**
     * Ends gateIntake. Its endpoint is inside the gate (unreachable), so NEVER use pathDone().
     * Advance when the robot is near the gate AND has stalled (velocity dropped), or on a hard timeout.
     */
    private boolean gateArrived() {
        return (distTo(GATE_X, GATE_Y) < GATE_REGION_DIST && follower.getVelocity().getMagnitude() < GATE_STALL_VEL)
                || h.timePassed(GATE_PUSH_MAX_TIME);
    }

    /** True once the current path is t-fraction complete — used to blend into the next path early. */
    private boolean pathAt(double t) {
        return follower.getCurrentTValue() > t;
    }

    private double distTo(double x, double y) {
        Pose p = follower.getPose();
        return Math.hypot(x - p.getX(), y - p.getY());
    }
}
