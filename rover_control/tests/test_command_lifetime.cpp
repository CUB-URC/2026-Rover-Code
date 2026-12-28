// Independent audit of receive-side command freshness. No drivers, ROS or I/O.
#include "rover/controller.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

namespace {
using namespace rover;
int failures = 0;
int assertions = 0;

void check(const char* label, bool ok) {
    ++assertions;
    if (!ok) ++failures;
    std::cout << (ok ? "PASS " : "FAIL ") << label << '\n';
}

void stopped(const char* label, const DriveOutput& out) {
    check(label, !out.enabled && out.linear == 0.0f && out.angular == 0.0f);
}

void active(const char* label, const DriveOutput& out) {
    check(label, out.enabled && out.linear == 0.5f && out.angular == -0.2f);
}

void start(RoverController& c, double t = 0.0) {
    c.handle_packet({1, SetModeCmd{Mode::Teleop}}, t);
    c.handle_packet({2, DriveCmd{0.5f, -0.2f}}, t);
}

void heartbeat() {
    RoverController c;
    start(c);
    c.handle_packet({3, Heartbeat{}}, 0.10);
    active("before expiry", c.update(0.149));
    stopped("at the 150 ms receive deadline", c.update(0.150));
    c.handle_packet({4, Heartbeat{}}, 0.40);
    c.handle_packet({5, Heartbeat{}}, 0.80);
    stopped("heartbeat alone", c.update(0.80));
    c.handle_packet({6, DriveCmd{0.5f, -0.2f}}, 0.81);
    stopped("drive after expiry without mode reselection", c.update(0.82));
    c.handle_packet({7, SetModeCmd{Mode::Teleop}}, 0.83);
    stopped("reselection alone", c.update(0.84));
    c.handle_packet({8, DriveCmd{0.5f, -0.2f}}, 0.85);
    active("reselection followed by fresh input", c.update(0.86));
}

void link_gaps() {
    RoverController c;
    start(c);
    stopped("whole link lost", c.update(0.60));
    c.handle_packet({3, Heartbeat{}}, 0.61);
    stopped("reconnect on heartbeat", c.update(0.62));

    RoverController stalled;
    start(stalled);
    // No intervening controller tick. Ingress must notice the elapsed deadline.
    stalled.handle_packet({3, Heartbeat{}}, 0.70);
    stopped("reconnection before next control tick", stalled.update(0.71));

    RoverController expired;
    start(expired);
    expired.handle_packet({3, DriveCmd{0.5f, -0.2f}}, 0.20);
    stopped("expired input replaced before next tick", expired.update(0.21));
}

void stop_release() {
    RoverController c;
    c.handle_packet({1, SetModeCmd{Mode::Autonomous}}, 0.0);
    c.set_autonomy_command(0.5f, -0.2f, 0.01);
    active("autonomous input admitted", c.update(0.02));
    c.handle_packet({2, EStopCmd{true}}, 0.03);
    stopped("software stop", c.update(0.04));
    c.set_autonomy_command(0.6f, 0.2f, 0.045);
    c.handle_packet({3, EStopCmd{false}}, 0.05);
    stopped("release must not revive autonomy", c.update(0.06));
    c.set_autonomy_command(0.5f, -0.2f, 0.07);
    stopped("release plus input without mode reselection", c.update(0.08));
    c.handle_packet({4, SetModeCmd{Mode::Autonomous}}, 0.09);
    stopped("no pre-grant autonomy", c.update(0.10));
    c.set_autonomy_command(0.5f, -0.2f, 0.11);
    active("fresh autonomous input", c.update(0.12));
    c.handle_packet({1, EStopCmd{true}}, 0.13);
    stopped("stale stop honored", c.update(0.14));
    c.handle_packet({2, EStopCmd{false}}, 0.90);
    check("old release after link loss remains stale", c.estopped());
    stopped("no restart after late release", c.update(0.91));
}

void modes_and_origins() {
    RoverController c;
    c.handle_packet({1, SetModeCmd{Mode::Autonomous}}, 0.0);
    c.set_autonomy_command(0.5f, -0.2f, 0.01);
    c.handle_packet({2, SetModeCmd{Mode::Teleop}}, 0.02);
    c.handle_packet({3, SetModeCmd{Mode::Autonomous}}, 0.03);
    stopped("mode round trip cannot restore autonomy", c.update(0.04));
    c.handle_packet({4, DriveCmd{0.5f, -0.2f}}, 0.05);
    stopped("wrong source ignored", c.update(0.06));
    c.set_autonomy_command(0.5f, -0.2f, 0.07);
    c.handle_packet({5, Heartbeat{}}, 0.21);
    stopped("autonomy also expires", c.update(0.23));

    RoverController wrap;
    wrap.handle_packet({65535, SetModeCmd{Mode::Teleop}}, 0.0);
    wrap.handle_packet({0, DriveCmd{0.5f, -0.2f}}, 0.01);
    active("16-bit sequence wrap", wrap.update(0.02));
    wrap.handle_packet({0, DriveCmd{0.5f, -0.2f}}, 0.15);
    stopped("duplicate cannot extend lifetime", wrap.update(0.17));

    RoverController invalid;
    start(invalid);
    invalid.handle_packet({3, DriveCmd{0.5f, std::numeric_limits<float>::quiet_NaN()}}, 0.02);
    stopped("nonfinite pair held in full", invalid.update(0.03));
}

void clocks() {
    RoverController a;
    start(a, 1.0);
    stopped("backward controller clock", a.update(0.95));
    a.handle_packet({3, DriveCmd{0.5f, -0.2f}}, 1.02);
    stopped("bad clock remains held", a.update(1.03));

    RoverController b;
    start(b);
    stopped("nonfinite clock", b.update(std::numeric_limits<double>::quiet_NaN()));
    b.handle_packet({3, EStopCmd{true}}, 0.01);
    check("a stop still latches under clock fault", b.estopped());
}
}  // namespace

int main() {
    heartbeat();
    link_gaps();
    stop_release();
    modes_and_origins();
    clocks();
    std::cout << assertions << " checks, " << failures << " failures\n";
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
