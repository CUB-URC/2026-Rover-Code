// Check the published DriveOutput against independent event-history properties.
// No networking, ROS, drivers or time-dependent sleeps.
#include "rover/controller.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <random>

namespace {
using namespace rover;

void require(bool property, const char* name, int run, int i) {
    if (!property) {
        std::cerr << "Violation " << name << " run=" << run << " step=" << i << '\n';
        std::exit(EXIT_FAILURE);
    }
}
}  // namespace

int main() {
    constexpr int runs = 1000;
    constexpr int steps = 1000;
    std::mt19937 rng(56073);
    unsigned enabled = 0;
    unsigned stopped = 0;
    for (int run = 0; run < runs; ++run) {
        RoverController c;
        auto seq = static_cast<uint16_t>(rng());
        bool latched = false;
        bool have_input = false;
        Mode source = Mode::Idle;
        double expiry = 0;
        double current = 0;
        for (int i = 0; i < steps; ++i) {
            // Use a nonuniform grid to cover bursts and gaps without relying on exact ties.
            current += rng() % 12 == 0 ? 0.65 : (rng() % 42) * 0.00097;
            if (current >= expiry) {
                source = Mode::Idle;
                have_input = false;
            }
            switch (rng() % 11) {
                case 0:
                case 1: {
                    const Mode requested = rng() % 2 ? Mode::Autonomous : Mode::Teleop;
                    c.handle_packet({++seq, SetModeCmd{requested}}, current);
                    if (!latched && requested != source) {
                        source = requested;
                        expiry = current + (requested == Mode::Autonomous ? 0.5 : 0.15);
                        have_input = false;
                    }
                    break;
                }
                case 2:
                case 3:
                    c.handle_packet({++seq, DriveCmd{0.25f, 0.5f}}, current);
                    if (source == Mode::Teleop) {
                        have_input = true;
                        expiry = current + 0.15;
                    }
                    break;
                case 4:
                case 5:
                    c.set_autonomy_command(-0.5f, -0.25f, current);
                    if (source == Mode::Autonomous) {
                        have_input = true;
                        expiry = current + 0.15;
                    }
                    break;
                case 6:
                    c.handle_packet({++seq, EStopCmd{true}}, current);
                    latched = true;
                    source = Mode::Idle;
                    have_input = false;
                    break;
                case 7:
                    c.handle_packet({++seq, EStopCmd{false}}, current);
                    latched = false;
                    source = Mode::Idle;
                    have_input = false;
                    break;
                case 8:
                    c.handle_packet({++seq, SetModeCmd{Mode::Idle}}, current);
                    source = Mode::Idle;
                    have_input = false;
                    break;
                case 9:
                    c.handle_packet({++seq, Heartbeat{}}, current);
                    break;
                default:
                    break;
            }
            const auto out = c.update(current);
            require(c.estopped() == latched, "stop latch", run, i);
            require(out.enabled == have_input, "freshness", run, i);
            if (out.enabled) {
                ++enabled;
                const bool teleop = source == Mode::Teleop;
                require(!latched && current < expiry && source != Mode::Idle, "permit", run, i);
                require(out.linear == (teleop ? 0.25f : -0.5f), "linear source", run, i);
                require(out.angular == (teleop ? 0.5f : -0.25f), "angular source", run, i);
            } else {
                ++stopped;
                require(out.linear == 0 && out.angular == 0, "zero when held", run, i);
            }
        }
    }
    std::cout << "seed 56073, " << enabled << " active, " << stopped << " held\n";
    return enabled && stopped ? EXIT_SUCCESS : EXIT_FAILURE;
}
