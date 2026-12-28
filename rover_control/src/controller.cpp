#include "rover/controller.hpp"

#include <cmath>
#include <stdexcept>

#include "rover/shaping.hpp"

namespace rover {

LedState led_for_mode(Mode mode) {
    switch (mode) {
        case Mode::Teleop: return LedState::Blue;
        case Mode::Autonomous: return LedState::Red;
        case Mode::Arrived: return LedState::FlashingGreen;
        default: return LedState::Off;
    }
}

RoverController::RoverController(ControllerConfig cfg)
    : cfg_(cfg), link_wd_(cfg.watchdog_timeout_s) {
    for (double seconds : {cfg_.teleop_timeout_s, cfg_.autonomy_timeout_s,
                           cfg_.watchdog_timeout_s, cfg_.autonomy_start_timeout_s}) {
        if (!std::isfinite(seconds) || seconds <= 0.0)
            throw std::invalid_argument("expected positive, finite timeouts");
    }
}

bool RoverController::is_fresh(uint16_t seq) const {
    if (!have_seq_) return true;
    // Keep the watermark across silence, including for a delayed stop release.
    const auto step = static_cast<uint16_t>(seq - last_seq_);
    return step > 0 && step < 0x8000;
}

bool RoverController::link_ok(double now_s) const {
    const double age = link_wd_.since_last(now_s);
    return !clock_fault_ && std::isfinite(now_s) && now_s >= last_time_s_ &&
           age >= 0.0 && age < cfg_.watchdog_timeout_s;
}

void RoverController::hold(StopReason reason) {
    mode_ = Mode::Idle;
    have_intent_ = false;
    intent_ = {};
    deadline_s_ = 0.0;
    held_for_ = reason;
    last_out_ = {};
    last_out_.reason = reason;
}

double RoverController::lifetime() const {
    return mode_ == Mode::Teleop ? cfg_.teleop_timeout_s : cfg_.autonomy_timeout_s;
}

void RoverController::local_estop() {
    estop_ = true;
    hold(StopReason::EStop);
}

bool RoverController::reset_clock_fault(double now_s) {
    if (!clock_fault_ || !std::isfinite(now_s) || now_s < 0.0) return false;
    local_estop();
    last_time_s_ = now_s;
    link_wd_ = Watchdog(cfg_.watchdog_timeout_s);
    clock_fault_ = false;
    return true;
}

bool RoverController::advance(double now_s) {
    // Apply expiry before refreshing the link or accepting an input. Otherwise
    // the first packet after a stalled update loop can hide the whole gap.
    if (clock_fault_ || !std::isfinite(now_s) || now_s < last_time_s_) {
        clock_fault_ = true;
        hold(StopReason::InvalidClock);
        return false;
    }
    last_time_s_ = now_s;
    if (mode_ != Mode::Teleop && mode_ != Mode::Autonomous) return true;
    const bool require_link = mode_ == Mode::Teleop || cfg_.stop_on_link_loss_in_autonomy;
    if (require_link && !link_ok(now_s)) {
        hold(StopReason::LinkLost);
    } else if (now_s >= deadline_s_) {
        hold(mode_ == Mode::Teleop ? StopReason::NoTeleopCmd : StopReason::NoAutonomyCmd);
    }
    return true;
}

void RoverController::receive(float linear, float angular, double now_s) {
    if (!std::isfinite(linear) || !std::isfinite(angular)) {
        hold(StopReason::InvalidInput);
        return;
    }
    intent_ = {sanitize(linear), sanitize(angular)};
    have_intent_ = true;
    deadline_s_ = now_s + lifetime();
}

bool RoverController::handle_bytes(const uint8_t* data, std::size_t len, double now_s) {
    auto pkt = decode(data, len);
    if (!pkt) {
        ++stats_.corrupt;
        return false;
    }
    return handle_packet(*pkt, now_s);
}

bool RoverController::handle_packet(const Packet& pkt, double now_s) {
    const auto* stop = std::get_if<EStopCmd>(&pkt.msg);
    if (stop && stop->engage) local_estop();
    if (!advance(now_s)) {
        // Consume ordered sequence numbers without accepting any motion or
        // release. A packet seen during a fault must not replay after reset.
        if (!std::holds_alternative<Telemetry>(pkt.msg) && is_fresh(pkt.seq)) {
            have_seq_ = true;
            last_seq_ = pkt.seq;
        }
        return false;
    }
    if (!is_fresh(pkt.seq)) {
        ++stats_.stale;
        return false;
    }
    if (std::holds_alternative<Telemetry>(pkt.msg)) return false;
    ++stats_.accepted;
    have_seq_ = true;
    last_seq_ = pkt.seq;
    link_wd_.feed(now_s);

    if (stop) {
        if (!stop->engage) {
            estop_ = false;
            hold(StopReason::Idle);
        }
    } else if (!estop_) {
        if (const auto* m = std::get_if<SetModeCmd>(&pkt.msg)) {
            if (m->mode != mode_) {
                hold(StopReason::Idle);
                mode_ = m->mode;
                if (mode_ == Mode::Teleop) deadline_s_ = now_s + lifetime();
                // The planner may need a longer window to provide its first
                // sample. No output until then. Repeats cannot renew this grant.
                if (mode_ == Mode::Autonomous)
                    deadline_s_ = now_s + cfg_.autonomy_start_timeout_s;
            }
        } else if (const auto* d = std::get_if<DriveCmd>(&pkt.msg);
                   d && mode_ == Mode::Teleop) {
            receive(d->linear, d->angular, now_s);
        }
    }
    return true;
}

void RoverController::set_autonomy_command(float linear, float angular, double now_s) {
    if (advance(now_s) && !estop_ && mode_ == Mode::Autonomous)
        receive(linear, angular, now_s);
}

DriveOutput RoverController::update(double now_s) {
    advance(now_s);
    DriveOutput out;
    out.led = led_for_mode(mode_);
    if (estop_) {
        out.reason = StopReason::EStop;
    } else if (mode_ != Mode::Teleop && mode_ != Mode::Autonomous) {
        out.reason = held_for_;
    } else if (!have_intent_) {
        out.reason = mode_ == Mode::Teleop ? StopReason::NoTeleopCmd : StopReason::NoAutonomyCmd;
    } else {
        out.linear = intent_.linear;
        out.angular = intent_.angular;
        out.enabled = true;
        out.reason = StopReason::None;
    }
    last_out_ = out;
    return out;
}

Packet RoverController::make_telemetry(uint16_t seq, float battery_v) const {
    return Packet{seq, Telemetry{last_out_.linear, last_out_.angular, mode_, estop_, battery_v}};
}

}  // namespace rover
