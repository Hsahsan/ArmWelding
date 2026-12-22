// Offline tests exercise the exact state machine used by the SOEM control loop.
#include "start_controller.h"
#include <cassert>
#include <cstdio>

using Frames = std::vector<DriveFeedback>;
constexpr int64_t ms = 1000000;
Frames frames(int axes, uint16_t sw = 0x40) { return Frames(axes, {1234, sw, 0}); }
void status(Frames &f, uint16_t sw) { for (auto &axis : f) axis.status = sw; }
StartRequest request(int axes, uint32_t id = 1) { return {id, 15, std::vector<int32_t>(axes, 50000)}; }
void no_setpoint(const StartController &c) {
    for (auto &o : c.outputs) assert(!(o.control & 0x10));
}
void to_wait(StartController &c, Frames &f) {
    assert(c.start(request(int(f.size())), 0, f, true));
    c.tick(0, f, true); assert(c.outputs[0].control == 0x106);
    status(f, 0x21); c.tick(4*ms, f, true); no_setpoint(c);
    status(f, 0x23); c.tick(8*ms, f, true); no_setpoint(c);
    status(f, 0x27); c.tick(12*ms, f, true); no_setpoint(c);
    assert(c.state == StartController::State::BrakeWait);
}

int64_t to_moving(StartController &c, Frames &f, int32_t target, int release_ms = 0,
                  uint32_t id = 1, int speed = 25, int64_t at = 0) {
    status(f, 0x27);
    assert(c.start({id, speed, std::vector<int32_t>(f.size(), target)}, at, f, true));
    c.tick(at + release_ms*ms, f, true);
    assert(c.state == StartController::State::Active);
    for (const auto &o : c.outputs) assert(o.control == 0x010f);
    c.tick(at + (release_ms+4)*ms, f, true);
    for (const auto &o : c.outputs) assert(o.control == 0x003f);
    status(f, 0x1027);
    const int64_t acknowledged = at + (release_ms+8)*ms;
    c.tick(acknowledged, f, true);
    for (const auto &o : c.outputs) assert(o.phase == StartController::Phase::Moving);
    return acknowledged;
}

// A PP drive retains its accepted target while Halt is set. Merely rewriting
// 607A cannot replace it; clearing Halt without a fresh bit-4 edge resumes it.
struct LatchedProfileDrive {
    int32_t target = 50000;
    uint16_t previous_control = 0x002f;
    int unintended_resumes = 0, replacements = 0;
    void apply(const StartController::Output &out) {
        const bool new_setpoint = (out.control & 0x10) && !(previous_control & 0x10);
        if ((previous_control & 0x100) && !(out.control & 0x100) && !new_setpoint)
            ++unintended_resumes;
        if (new_setpoint) { target = out.target; ++replacements; }
        previous_control = out.control;
    }
};

void test_stop_and_replacement_hold_halt() {
    StartController c(2, 250, 150); auto f = frames(2);
    const int64_t ack = to_moving(c, f, 50000, 250);
    LatchedProfileDrive drive;
    c.stop(ack + 10*ms, f); drive.apply(c.outputs[0]);
    assert(c.outputs[0].completion_budget == 0);
    for (int t = 0; t <= 10000; t += 10) {
        c.tick(ack + (10+t)*ms, f, true);
        drive.apply(c.outputs[0]);
        assert(c.outputs[0].control == 0x010f);
        assert(c.outputs[1].control == 0x010f);
    }
    assert(!c.busy() && c.outputs[0].phase == StartController::Phase::Holding);
    assert(drive.target == 50000 && drive.unintended_resumes == 0);

    const int64_t restart = ack + 11000*ms;
    assert(c.start({2, 25, {90000, 80000}}, restart, f, true));
    drive.apply(c.outputs[0]); assert(c.outputs[0].control == 0x010f);
    c.tick(restart + 249*ms, f, true); drive.apply(c.outputs[0]);
    c.tick(restart + 250*ms, f, true); drive.apply(c.outputs[0]);
    assert(c.outputs[0].target == 90000 && c.outputs[0].control == 0x010f);
    // Keep the old acknowledgement high: Halt must remain set while clearing it.
    c.tick(restart + 300*ms, f, true); drive.apply(c.outputs[0]);
    assert(c.outputs[0].control == 0x010f && drive.target == 50000);
    status(f, 0x27);
    c.tick(restart + 304*ms, f, true); drive.apply(c.outputs[0]);
    assert(c.outputs[0].control == 0x003f);
    assert(drive.target == 90000 && drive.replacements == 1 && drive.unintended_resumes == 0);

    // STEP replaces only its selected axis; other stopped axes retain Halt.
    status(f, 0x1027); c.tick(restart + 308*ms, f, true);
    c.stop(restart + 310*ms, f); drive.apply(c.outputs[0]);
    c.tick(restart + 660*ms, f, true); drive.apply(c.outputs[0]);
    assert(!c.busy());
    assert(c.step(0, 4321, 1, restart + 700*ms, f, true));
    drive.apply(c.outputs[0]); assert(c.outputs[0].control == 0x010f);
    c.tick(restart + 704*ms, f, true); drive.apply(c.outputs[0]);
    assert(c.outputs[0].control == 0x010f && c.outputs[1].control == 0x010f);
    f[0].status = 0x27;
    c.tick(restart + 708*ms, f, true); drive.apply(c.outputs[0]);
    assert(drive.target == f[0].position + 4321);
    assert(drive.replacements == 2 && drive.unintended_resumes == 0);
    assert(c.outputs[1].phase == StartController::Phase::Holding && c.outputs[1].control == 0x010f);
}

void test_motion_progress_and_completion_deadlines() {
    // Frozen feedback, including the observed +/-5-count noise, cannot keep busy forever.
    for (bool noise : {false, true}) {
        StartController c(1, 0, 150); auto f = frames(1);
        const int64_t ack = to_moving(c, f, 50000);
        for (int t=4; t<3000; t+=4) {
            f[0].position = 1234 + (noise ? t%11 - 5 : 0);
            c.tick(ack + t*ms, f, true);
            assert(c.state == StartController::State::Active);
        }
        c.tick(ack + 3000*ms, f, true);
        assert(c.state == StartController::State::Stopping && c.reason == "motion_no_progress");
        assert(c.outputs[0].control == 0x010f && c.outputs[0].completion_budget == 0);
        c.tick(ack + 3350*ms, f, true); assert(c.outputs[0].control == 0);
        c.tick(ack + 3600*ms, f, true); assert(c.state == StartController::State::Fault);
        assert(!c.pending()); no_setpoint(c);
    }
    // Progress accumulates across 4ms samples: 1RPM gives only 8-9 pulses per tick.
    StartController slow(1, 0, 150); auto moving = frames(1);
    const int32_t target = 1234 + 8000;
    const int64_t ack = to_moving(slow, moving, target, 0, 1, 150);
    const int64_t budget = slow.outputs[0].completion_budget;
    bool finished = false;
    for (int t=4; t<=4000; t+=4) {
        if (t == 200) slow.rpm = 1;
        const int64_t travelled = std::min<int64_t>(8000, int64_t(t)*131072/60000);
        moving[0].position = int32_t(1234 + travelled);
        moving[0].status = travelled == 8000 ? 0x1427 : 0x1027;
        slow.tick(ack + t*ms, moving, true);
        assert(slow.state == StartController::State::Active);
        if (travelled == 8000) { finished = true; assert(!slow.busy()); break; }
        assert(slow.outputs[0].completion_budget == budget);
    }
    assert(finished);

    // Small improvements avoid the 3s stall check but cannot extend the total budget.
    StartController creep(1, 0, 150); auto creeping = frames(1);
    const int64_t creep_ack = to_moving(creep, creeping, 11234);
    const int64_t fixed_budget = creep.outputs[0].completion_budget;
    for (int t=1000; t<=30000 && creep.state == StartController::State::Active; t+=1000) {
        creeping[0].position = 1234 + (t/1000)*32;
        creep.rpm = t%2000 ? 150 : 1;
        creep.tick(creep_ack + t*ms, creeping, true);
        if (creep.state == StartController::State::Active)
            assert(creep.outputs[0].completion_budget == fixed_budget);
    }
    assert(creep.state == StartController::State::Stopping && creep.reason == "motion_timeout");

    // Entering the final window starts one settling deadline, not one per re-entry.
    StartController near(1, 0, 150); auto settling = frames(1);
    const int64_t near_ack = to_moving(near, settling, 1265);
    for (int t=4; t<3000; t+=4) {
        settling[0].position = 1234 + (t%8 ? -2 : 2); // distances 33/29; no bit10
        near.tick(near_ack + t*ms, settling, true);
        assert(near.state == StartController::State::Active);
    }
    near.tick(near_ack + 3000*ms, settling, true);
    assert(near.reason == "motion_no_progress" && near.state == StartController::State::Stopping);

    // Full signed-32 position spans must yield a finite budget without overflow.
    StartController span(1, 0, 150); auto far = frames(1);
    far[0].position = INT32_MIN;
    to_moving(span, far, INT32_MAX);
    assert(span.outputs[0].completion_budget > 1000000000000000LL);
}

void test_old_watchdogs_and_hardware_fault_cancellation() {
    StartController c(1, 0, 150); auto f = frames(1);
    const int64_t ack = to_moving(c, f, 50000);
    c.tick(ack + 2900*ms, f, true);
    c.stop(ack + 2901*ms, f);
    assert(c.outputs[0].completion_budget == 0 && c.outputs[0].near_since == -1);
    c.tick(ack + 3300*ms, f, true);
    c.tick(ack + 100000*ms, f, true);
    assert(c.state == StartController::State::Active && !c.busy());
    const int64_t fresh_ack = to_moving(c, f, 70000, 0, 2, 1, ack + 101000*ms);
    c.tick(fresh_ack + 2999*ms, f, true);
    assert(c.state == StartController::State::Active); // old deadline did not survive Stop
    f[0].error = 0x0234; f[0].status = 0x0218;
    c.tick(fresh_ack + 3000*ms, f, true);
    assert(c.reason == "drive_fault" && c.outputs[0].completion_budget == 0);
    f[0].error = 0; f[0].status = 0x40;
    c.tick(fresh_ack + 3350*ms, f, true);
    c.tick(fresh_ack + 3600*ms, f, true);
    assert(c.state == StartController::State::Fault && !c.pending());
    assert(c.reset(fresh_ack + 3700*ms, f));
    c.tick(fresh_ack + 4001*ms, f, true);
    c.tick(fresh_ack + 100000*ms, f, true);
    assert(c.state == StartController::State::Standby && !c.busy());
    assert(c.outputs[0].control == 0 && c.outputs[0].target == f[0].position);
    assert(c.outputs[0].completion_budget == 0); no_setpoint(c);
    to_moving(c, f, 90000, 0, 3, 1, fresh_ack + 101000*ms);
    assert(c.outputs[0].target == 90000); // only the fresh authorized target returns

    // The observed J2 reverse-direction fault still stops the entire connected group.
    StartController group(2, 0, 150); auto pair = frames(2);
    const int64_t group_ack = to_moving(group, pair, 50000);
    pair[0].position += 1000; pair[1].position -= 1000;
    pair[1].status = 0x0218; pair[1].error = 0x0234;
    group.tick(group_ack + 100*ms, pair, true);
    assert(group.state == StartController::State::Stopping && group.reason == "drive_fault");
    assert(group.outputs[0].control == 0x010f && group.outputs[1].control == 0);
    assert(!group.pending());
    for (const auto &o : group.outputs) assert(o.completion_budget == 0);
}

int main() {
    // Connecting / ticking with good feedback never enables or releases BK.
    for (int axes : {1, 3, 6}) {
        StartController c(axes, 250, 500); auto f = frames(axes);
        for (int tick=0; tick < 100; ++tick) {
            c.tick(tick*4*ms, f, true);
            for (auto &o : c.outputs) assert(o.control == 0);
        }
        assert(!c.step(0, 100, 15, 0, f, true));
    }
    // A complete start needs CiA402 acknowledgement AND full brake delay.
    for (int axes : {1, 6}) {
        StartController c(axes, 250, 500); auto f = frames(axes);
        to_wait(c, f);
        c.tick(261*ms, f, true); no_setpoint(c); assert(c.pending());
        c.tick(262*ms, f, true); no_setpoint(c); assert(!c.pending());
        assert(c.state == StartController::State::Active);
        c.tick(266*ms, f, true); assert(c.outputs[0].control == 0x3f);
        for (auto &o : c.outputs) assert(o.target == 50000);
        assert(!c.start(request(axes, 2), 267*ms, f, true)); // duplicate click while moving
        status(f, 0x1027); c.tick(270*ms, f, true);
        status(f, 0x1427); c.tick(274*ms, f, true);
        assert(c.busy()); // stale target-reached flag is insufficient
        for (auto &axis : f) axis.position=50000;
        c.tick(278*ms, f, true); assert(!c.busy());
        assert(!c.start(request(axes, 1), 280*ms, f, true)); // stale request id
        c.stop(282*ms, f, true);
        for (int t=286; t<1500; t+=4) { c.tick(t*ms, f, true); no_setpoint(c); }
        assert(c.settled_disabled());
        for (auto &o : c.outputs) assert(o.control == 0);
    }
    // STOP during any enable stage or brake wait can never execute old targets.
    for (int at : {0, 4, 8, 12, 200}) {
        StartController c(1, 250, 150); auto f=frames(1);
        assert(c.start(request(1), 0, f, true));
        c.tick(0, f, true);
        if (at>=4) { status(f, 0x21); c.tick(4*ms, f, true); }
        if (at>=8) { status(f, 0x23); c.tick(8*ms, f, true); }
        if (at>=12) { status(f, 0x27); c.tick(12*ms, f, true); }
        c.stop(at*ms, f); assert(!c.pending());
        for (int t=at+4; t<at+1400; t+=4) { c.tick(t*ms, f, true); no_setpoint(c); }
        assert(c.state == StartController::State::Standby);
        c.tick((at+2000)*ms,f,true); no_setpoint(c);
    }
    // WKC loss and hardware faults cancel even if feedback later recovers.
    for (bool fault : {false, true}) {
        StartController c(1,250,150); auto f=frames(1); to_wait(c,f);
        if (fault) f[0].error=0x2312;
        c.tick(100*ms,f,fault);
        assert(!c.pending());
        f[0].error=0;
        for(int t=104;t<1500;t+=4) { c.tick(t*ms,f,true); no_setpoint(c); }
        assert(c.state==StartController::State::Fault);
        assert(!c.start(request(1,2),1500*ms,f,true));
        assert(c.reset(1600*ms,f));
        c.tick(1604*ms,f,true); assert(c.outputs[0].control==0x80);
        c.tick(1904*ms,f,true); assert(c.outputs[0].control==0);
        assert(c.state==StartController::State::Standby); // never auto-enable after reset
    }
    StartController timeout(1,250,150); auto disabled=frames(1);
    assert(timeout.start(request(1),0,disabled,true));
    timeout.tick(3001*ms,disabled,true); assert(!timeout.pending());
    assert(timeout.outputs[0].control == 0); // A failed enable must not emit 0x010f.
    for(int t=3005;t<4500;t+=4) { timeout.tick(t*ms,disabled,true); no_setpoint(timeout); }
    assert(timeout.state==StartController::State::Fault);
    StartController overflow(1,250,150); auto enabled=frames(1,0x27);
    overflow.state=StartController::State::Active;
    assert(!overflow.step(0,INT64_MAX,15,0,enabled,true));
    // Strict atomic request decoding: no partial axes, overflow, extra tokens or zero speed.
    StartRequest parsed;
    assert(parse_start_request("START_TARGETS 1 15 1 -200",1,parsed));
    assert(parsed.targets[0]==-200);
    assert(parse_start_request("START_TARGETS 1 500 1 -200",1,parsed) && parsed.rpm==500);
    for (auto bad : {"START_TARGETS 1 15 2 100", "START_TARGETS 1 0 1 100",
                     "START_TARGETS 1 501 1 100",
                     "START_TARGETS 1 15 1 2147483648", "START_TARGETS 1 15 1 1 extra",
                     "START_TARGETS -1 15 1 10", "START_TARGETS 1 15 1"})
        assert(!parse_start_request(bad,1,parsed));
    test_stop_and_replacement_hold_halt();
    test_motion_progress_and_completion_deadlines();
    test_old_watchdogs_and_hardware_fault_cancellation();
    // Free-Drive enables servo (releasing DO2 brake), switches to PT mode (mode=4, 0 torque),
    // tracks hand-pulled encoder positions, and locks cleanly on exit or START_TARGETS.
    {
        StartController fd(2, 250, 150);
        auto f = frames(2);
        assert(fd.set_free_drive(true, 0, f, true));
        fd.tick(0, f, true);
        status(f, 0x21); fd.tick(4*ms, f, true);
        status(f, 0x23); fd.tick(8*ms, f, true);
        status(f, 0x27); fd.tick(12*ms, f, true);
        assert(fd.state == StartController::State::BrakeWait);
        fd.tick(262*ms, f, true);
        assert(fd.state == StartController::State::FreeDrive && !fd.busy());
        assert(fd.outputs[0].mode == 4 && fd.outputs[0].control == 0x000f);
        // Simulate pulling the arm by hand to new positions
        f[0].position = 98765;
        f[1].position = -43210;
        fd.tick(300*ms, f, true);
        assert(fd.outputs[0].target == 98765 && fd.outputs[1].target == -43210);
        assert(fd.outputs[0].mode == 4);
        // Lock position (exit Free-Drive) -> returns to Active PP mode (mode=1) holding current position
        assert(fd.set_free_drive(false, 304*ms, f, true));
        assert(fd.state == StartController::State::Active && !fd.busy());
        assert(fd.outputs[0].mode == 1 && fd.outputs[0].control == 0x010f && fd.outputs[0].target == 98765);
        // Re-enter Free-Drive from Active and then launch START_TARGETS directly
        assert(fd.set_free_drive(true, 310*ms, f, true));
        fd.tick(560*ms, f, true);
        assert(fd.state == StartController::State::FreeDrive);
        assert(fd.start({1, 25, {100000, -40000}}, 600*ms, f, true));
        fd.tick(850*ms, f, true);
        assert(fd.state == StartController::State::Active && fd.outputs[0].mode == 1);
    }
    // Enable-before-release and lock-before-disable sequencing (prevents J3 gravity sag).
    {
        StartController seq(2, 250, 150);
        auto f = frames(2);
        assert(seq.start(request(2, 1), 0, f, true));
        seq.tick(0, f, true, false, true);
        status(f, 0x21); seq.tick(4*ms, f, true, false, true);
        status(f, 0x23); seq.tick(8*ms, f, true, false, true);
        status(f, 0x27); seq.tick(12*ms, f, true, false, true);
        assert(seq.state == StartController::State::BrakeWait);
        // While P04.05=1 SDO is still in flight (brake_released=false), servo holds 0x010f and stays in BrakeWait.
        seq.tick(400*ms, f, true, false, false);
        assert(seq.state == StartController::State::BrakeWait && seq.outputs[0].control == 0x010f);
        // Once P04.05=1 is confirmed at 410ms, controller still waits full release_ns (250ms) before Active.
        seq.tick(410*ms, f, true, true, false);
        assert(seq.state == StartController::State::BrakeWait);
        seq.tick(659*ms, f, true, true, false);
        assert(seq.state == StartController::State::BrakeWait);
        seq.tick(660*ms, f, true, true, false);
        assert(seq.state == StartController::State::Active);
        // On shutdown stop: Stopping -> BrakeEngage keeps 0x010f while brake_locked=false, then disables on brake_locked=true.
        seq.stop(700*ms, f, true);
        assert(seq.state == StartController::State::Stopping);
        seq.tick(1050*ms, f, true, false, false);
        assert(seq.state == StartController::State::BrakeEngage && seq.outputs[0].control == 0x010f);
        seq.tick(1100*ms, f, true, false, false);
        assert(seq.state == StartController::State::BrakeEngage && seq.outputs[0].control == 0x010f);
        seq.tick(1110*ms, f, true, false, true);
        assert(seq.state == StartController::State::BrakeEngage && seq.outputs[0].control == 0);
        seq.tick(1360*ms, f, true, false, true);
        assert(seq.state == StartController::State::Standby);
    }
    // On-the-fly BLEND_TARGETS while ACTIVE updates target without Halt (0x0100) or BrakeWait.
    {
        int brpm = 0;
        std::vector<int32_t> bpos;
        assert(parse_blend_request("BLEND_TARGETS 80 2 60000 70000", 2, brpm, bpos));
        assert(brpm == 80 && bpos.size() == 2 && bpos[0] == 60000 && bpos[1] == 70000);
        assert(!parse_blend_request("BLEND_TARGETS 0 2 60000 70000", 2, brpm, bpos));
        StartController bc(2, 250, 150);
        auto bf = frames(2);
        assert(!bc.blend_targets({60000, 70000}, 80, 0, bf, true)); // Standby must reject
        const int64_t ack = to_moving(bc, bf, 50000, 250);
        // Asymmetric blend: axis 0 moves 40000, axis 1 moves 80000 -> speed_ratio 0.5 and 1.0.
        bf[0].position = 50000;
        bf[1].position = 50000;
        assert(bc.blend_targets({90000, 130000}, 80, ack + 20*ms, bf, true));
        assert(bc.state == StartController::State::Active);
        assert(bc.outputs[0].control == 0x002f && bc.outputs[0].target == 90000);
        assert(bc.outputs[0].speed_ratio > 0.49 && bc.outputs[0].speed_ratio < 0.51);
        assert(bc.outputs[1].speed_ratio == 1.0);
        assert(!(bc.outputs[0].control & 0x0100)); // Never sets Halt during blend!
        status(bf, 0x27);
        bc.tick(ack + 24*ms, bf, true);
        assert(bc.outputs[0].control == 0x003f && bc.outputs[0].phase == StartController::Phase::NewSetpoint);
        status(bf, 0x1027);
        bc.tick(ack + 28*ms, bf, true);
        assert(bc.outputs[0].phase == StartController::Phase::Moving && bc.outputs[0].control == 0x002f);
    }
    // Re-arming START_TARGETS from settled Active sets rearm_from_active=true (preserves weld across P2->P3 BrakeWait).
    {
        StartController wc(6, 250, 150);
        auto wf = frames(6);
        assert(wc.start(request(6, 1), 0, wf, true));
        assert(!wc.rearm_from_active);
        status(wf, 0x21); wc.tick(4*ms, wf, true);
        status(wf, 0x23); wc.tick(8*ms, wf, true);
        status(wf, 0x27); wc.tick(12*ms, wf, true);
        assert(wc.state == StartController::State::BrakeWait && !wc.rearm_from_active);
        wc.tick(262*ms, wf, true);
        assert(wc.state == StartController::State::Active);
        wc.tick(266*ms, wf, true);
        status(wf, 0x1027); wc.tick(270*ms, wf, true);
        for (auto &a : wf) a.position = 50000;
        status(wf, 0x1427); wc.tick(274*ms, wf, true);
        assert(!wc.busy() && wc.state == StartController::State::Active);
        // Launching P2->P3 from settled Active enters BrakeWait with rearm_from_active == true.
        assert(wc.start(StartRequest{2, 15, std::vector<int32_t>(6, 80000)}, 300*ms, wf, true));
        assert(wc.state == StartController::State::BrakeWait && wc.rearm_from_active);
        wc.tick(550*ms, wf, true);
        assert(wc.state == StartController::State::Active);
        // Stopping and disabling clears rearm_from_active.
        wc.stop(600*ms, wf, true);
        for (int t = 604; t < 1600; t += 4) wc.tick(t*ms, wf, true);
        assert(wc.state == StartController::State::Standby && !wc.rearm_from_active);
    }
    // Synchronized 250 Hz CSP path (START_PATH): strict parsing, CspSettle -> CspRun S-curve -> CspFinish -> PP Idle,
    // preserves rearm_from_active for welding relay, handles STOP and WKC loss cleanly.
    {
        PathRequest pr;
        assert(parse_path_request("START_PATH 7 150 2 3 1000 500 2000 1000 3000 1500", 2, pr));
        assert(pr.id == 7 && pr.rpm == 150 && pr.waypoints.size() == 3);
        assert(pr.waypoints[0][0] == 1000 && pr.waypoints[2][1] == 1500);
        for (auto bad : {
            "START_PATH 0 150 2 1 100 200",
            "START_PATH 1 0 2 1 100 200",
            "START_PATH 1 501 2 1 100 200",
            "START_PATH 1 150 3 1 100 200 300",
            "START_PATH 1 150 2 0",
            "START_PATH 1 150 2 401 1 2",
            "START_PATH 1 150 2 2 100 200 300",
            "START_PATH 1 150 2 1 100 200 extra",
            "START_PATH 1 150 2 1 2147483648 200",
        }) {
            assert(!parse_path_request(bad, 2, pr));
        }

        // 1) Start path from settled Active (simulating P2->P3 with weld relay ON -> rearm_from_active=true).
        StartController csp(2, 250, 150);
        auto cf = frames(2, 0x27);
        csp.state = StartController::State::Active;
        cf[0].position = 10000;
        cf[1].position = 20000;
        PathRequest req{1, 150, {{50000, 40000}, {90000, 60000}, {130000, 80000}}};
        assert(csp.start_path(req, 0, cf, true));
        assert(csp.state == StartController::State::BrakeWait && csp.rearm_from_active && csp.busy());
        csp.tick(250*ms, cf, true);
        assert(csp.state == StartController::State::Active);
        assert(csp.outputs[0].phase == StartController::Phase::CspSettle);
        assert(csp.outputs[0].mode == 8 && csp.outputs[1].mode == 8);
        assert(csp.outputs[0].target == 10000 && csp.outputs[1].target == 20000);
        // Settle holds 0 step for 20 ms (5 cycles) before entering CspRun.
        for (int t = 254; t < 270; t += 4) {
            csp.tick(t*ms, cf, true);
            assert(csp.outputs[0].phase == StartController::Phase::CspSettle);
            assert(csp.outputs[0].target == 10000 && csp.outputs[1].target == 20000);
        }
        csp.tick(270*ms, cf, true);
        assert(csp.outputs[0].phase == StartController::Phase::CspRun);
        int32_t prev0 = cf[0].position, prev1 = cf[1].position;
        int64_t max_step0 = 0;
        int64_t t_ms = 274;
        for (; t_ms < 5000; t_ms += 4) {
            csp.tick(t_ms*ms, cf, true);
            if (!csp.busy()) break;
            if (csp.outputs[0].phase == StartController::Phase::CspRun) {
                assert(csp.outputs[0].mode == 8 && csp.outputs[1].mode == 8);
                assert(csp.outputs[0].control == 0x000f && csp.outputs[1].control == 0x000f);
                const int64_t d0 = int64_t(csp.outputs[0].target) - prev0;
                const int64_t d1 = int64_t(csp.outputs[1].target) - prev1;
                assert(d0 >= 0 && d1 >= 0);
                max_step0 = std::max(max_step0, d0);
                // Exact 2:1 synchronization ratio along entire path: (p0 - 10000) == 2 * (p1 - 20000) within 2 pulses!
                const int64_t rel0 = int64_t(csp.outputs[0].target) - 10000;
                const int64_t rel1 = int64_t(csp.outputs[1].target) - 20000;
                assert(std::llabs(rel0 - 2 * rel1) <= 2);
                prev0 = csp.outputs[0].target;
                prev1 = csp.outputs[1].target;
            }
            // Simulate servo tracking commanded position smoothly.
            cf[0].position = csp.outputs[0].target;
            cf[1].position = csp.outputs[1].target;
        }
        assert(!csp.busy() && csp.state == StartController::State::Active);
        assert(csp.outputs[0].mode == 1 && csp.outputs[1].mode == 1);
        assert(csp.outputs[0].phase == StartController::Phase::Idle);
        assert(cf[0].position == 130000 && cf[1].position == 80000);
        assert(max_step0 > 100 && max_step0 < 2000);

        // 2) STOP mid-CspRun immediately switches back to PP mode (1) Halt (0x010f) at live position.
        PathRequest req2{2, 150, {{250000, 140000}}};
        assert(csp.start_path(req2, (t_ms + 10)*ms, cf, true));
        csp.tick((t_ms + 260)*ms, cf, true);
        csp.tick((t_ms + 280)*ms, cf, true);
        csp.tick((t_ms + 360)*ms, cf, true);
        assert(csp.outputs[0].phase == StartController::Phase::CspRun);
        const int32_t live0 = cf[0].position;
        csp.stop((t_ms + 364)*ms, cf, false);
        assert(csp.outputs[0].mode == 1 && csp.outputs[0].control == 0x010f);
        assert(csp.outputs[0].target == live0 && csp.outputs[0].phase == StartController::Phase::Halting);
        assert(!csp.pending());
        csp.tick((t_ms + 720)*ms, cf, true);
        assert(!csp.busy() && csp.outputs[0].phase == StartController::Phase::Holding);

        // 3) WKC loss mid-CspRun triggers Stopping -> BrakeEngage -> Fault.
        PathRequest req3{3, 150, {{300000, 160000}}};
        assert(csp.start_path(req3, (t_ms + 800)*ms, cf, true));
        csp.tick((t_ms + 1050)*ms, cf, true);
        csp.tick((t_ms + 1070)*ms, cf, true);
        csp.tick((t_ms + 1100)*ms, cf, false);
        assert(csp.state == StartController::State::Stopping && csp.reason == "wkc_mismatch");
    }
    // Er.730 encoder battery low WARNING (SW bit 7=1, bit 3=0, ERR=0x7305) is NOT a fault and does not block motion;
    // real Er.731 fault (bit 3=1) or any other error code MUST still fault and block motion.
    {
        DriveFeedback warn_ready{1000, 0x02A1, 0x7305};
        DriveFeedback warn_standby{1000, 0x02D0, 0x7305};
        DriveFeedback warn_enabled{1000, 0x02B7, 0x7305};
        assert(warn_ready.battery_warning_only() && !warn_ready.fault());
        assert(warn_standby.battery_warning_only() && !warn_standby.fault());
        assert(warn_enabled.battery_warning_only() && !warn_enabled.fault() && warn_enabled.enabled());

        DriveFeedback real_er731{1000, 0x0218, 0x7305};
        DriveFeedback non_warn_7305{1000, 0x0221, 0x7305};
        DriveFeedback other_err_with_warn{1000, 0x02A1, 0x2312};
        assert(!real_er731.battery_warning_only() && real_er731.fault());
        assert(!non_warn_7305.battery_warning_only() && non_warn_7305.fault());
        assert(!other_err_with_warn.battery_warning_only() && other_err_with_warn.fault());

        StartController wc(1, 250, 150);
        std::vector<DriveFeedback> wf{warn_standby};
        assert(wc.start(request(1, 1), 0, wf, true));
        wf[0].status = 0x02A1; wc.tick(4*ms, wf, true);
        wf[0].status = 0x02A3; wc.tick(8*ms, wf, true);
        wf[0].status = 0x02B7; wc.tick(12*ms, wf, true);
        assert(wc.state == StartController::State::BrakeWait);
        wc.tick(262*ms, wf, true);
        assert(wc.state == StartController::State::Active);
    }
    puts("start_controller_test: PASS (enable/brake/STOP/QUIT/fault/WKC gates, Er.730 warning-only, Free-Drive PT mode, BLEND_TARGETS, CSP START_PATH 250Hz S-curve, rearm_from_active, latched-target Halt, progress/noise/settling/completion deadlines, 1RPM, reset cancellation)");
}
