// SPDX-License-Identifier: GPL-3.0-or-later
//
// The ALE link controller (src/ale_link.h) alone, in virtual time: two stations, each a
// Controller with its own modulator and receiver, on a simulated half-duplex channel at
// 8 kHz with white Gaussian noise (SNR in 3 kHz, as tests/make_ale_wav.cpp gives it). No
// sockets, no real time. docs/ale-link.md describes the cases and their figures.
//
//   ale_link_test [--quick]
//
// Addresses are made-up test values.

#include "ale_link.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace al = gale::alelink;

namespace {

int failures = 0;

#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (!(cond)) {                                                     \
            ++failures;                                                    \
            std::printf("  FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
            std::printf(__VA_ARGS__);                                      \
            std::printf("\n");                                             \
        }                                                                  \
    } while (0)

constexpr double AMP = 8000;  // peak, as tests/make_ale_wav.cpp
constexpr int STEP = 80;      // 10 ms at 8 kHz
constexpr double LEVEL_BLOCK_MS = 100, LEVEL_HANG_MS = 300;

struct Station {
    std::string name;
    al::Controller ctl;
    al::Rx rx;
    al::Level level;
    std::vector<int16_t> txq;  // audio still to go out
    size_t txpos = 0;
    double phase = 0;
    bool present = true;
    int air_channel = 0; // Simulated tuning for the audio relay.
    std::string refuse;  // non-empty: the station's controller does not key a frame (TXFAIL)
    int refused = 0;
    std::vector<al::Event> events;
    std::vector<std::pair<double, double>> tx_spans;  // on-air start and end, ms
    std::vector<double> word_latency;                  // decoded word end minus true end, ms
    Station(const std::string& n, al::Config c)
        : name(n), ctl(c), rx({0.0}, 3, [this](const al::RxWord& w) { ctl.on_word(w, now); }, c.aqc_enabled),
          level(4.0, LEVEL_BLOCK_MS, LEVEL_HANG_MS) {}
    double now = 0;
    bool keyed() const { return txpos < txq.size(); }
};

al::Config config(const std::string& self) {
    al::Config c;
    c.self = self;
    return c;
}

struct Sim {
    Station a, b;
    double snr_db;
    std::mt19937 rng;
    std::normal_distribution<double> n01{0.0, 1.0};
    double sigma;
    double t = 0;  // ms
    // An interferer on the channel: [from, to) ms, audio power over the noise (dB).
    double int_from = -1, int_to = -1, int_db = 20;
    // Each frame's end as its player's (TXDONE end=): the true end, marked played. Else the step's end.
    bool played_end = false;
    bool report_a_audio = false;
    double a_feed_resume = -1;
    std::vector<int16_t> held_a_audio;

    Sim(al::Config ca, al::Config cb, double snr, unsigned seed)
        : a("A", ca), b("B", cb), snr_db(snr), rng(seed) {
        sigma = std::sqrt(AMP * AMP / 2 / std::pow(10, snr / 10) / 0.75);
    }

    void step_station(Station& s) {
        s.now = t;
        s.ctl.tick(t);
        if (auto w = s.ctl.take_tx(t)) {
            if (!s.refuse.empty()) {  // the controller's gates refused it: nothing goes on the air
                ++s.refused;
                s.ctl.on_tx_failed(t, s.refuse);
                for (auto& e : s.ctl.take_events()) s.events.push_back(e);
                return;
            }
            auto audio = al::modulate(*w, 8000, AMP, s.phase);
            s.txq = std::move(audio);
            s.txpos = 0;
            s.tx_spans.push_back({t, t + s.txq.size() / 8.0});
        }
        for (auto& e : s.ctl.take_events()) s.events.push_back(e);
    }

    // One 10 ms step: each station's receiver gets the other's audio plus noise, or
    // silence while it transmits itself.
    void step() {
        step_station(a);
        step_station(b);
        int16_t ra[STEP], rb[STEP];
        for (int i = 0; i < STEP; ++i) {
            const double sa = a.air_channel == b.air_channel && a.keyed() ? a.txq[a.txpos] : 0.0;
            const double sb = a.air_channel == b.air_channel && b.present && b.keyed() ? b.txq[b.txpos] : 0.0;
            double intf = 0;
            if (t >= int_from && t < int_to) intf = sigma * std::pow(10, int_db / 20) * n01(rng);
            const double na = sigma * n01(rng) + intf, nb = sigma * n01(rng) + intf;
            ra[i] = int16_t(std::clamp(std::lround(a.keyed() ? 0.0 : sb + na), -32768L, 32767L));
            rb[i] = int16_t(std::clamp(std::lround(b.keyed() ? 0.0 : sa + nb), -32768L, 32767L));
            if (a.keyed()) ++a.txpos;
            if (b.keyed()) ++b.txpos;
        }
        t += STEP / 8.0;
        for (Station* s : {&a, &b}) {
            if (s == &b && !b.present) continue;
            s->now = t;
            const int16_t* r = s == &a ? ra : rb;
            if (s == &a && a_feed_resume >= 0) {
                held_a_audio.insert(held_a_audio.end(), r, r + STEP);
                if (t >= a_feed_resume) {
                    for (size_t off = 0; off < held_a_audio.size(); off += STEP) {
                        const double block_end = t - (held_a_audio.size() - off - STEP) / 8.0;
                        s->rx.push(held_a_audio.data() + off, STEP, block_end);
                        s->level.push(held_a_audio.data() + off, STEP, block_end);
                    }
                    held_a_audio.clear();
                    s->ctl.heard(t);
                    a_feed_resume = -1;
                }
            } else {
                s->rx.push(r, STEP, t);
                s->level.push(r, STEP, t);
                if (s == &a && report_a_audio) s->ctl.heard(t);
            }
            s->ctl.set_busy(s->level.busy(t), t);
            if (!s->txq.empty() && s->txpos >= s->txq.size()) {
                s->txq.clear();
                s->txpos = 0;
                if (played_end) s->ctl.on_tx_done(s->tx_spans.back().second, true);
                else s->ctl.on_tx_done(t);
            }
        }
    }

    void run_until(double t_end) {
        while (t < t_end) step();
    }
    template <class F>
    bool run_until(double t_max, F done) {
        while (t < t_max) {
            step();
            if (done()) return true;
        }
        return false;
    }
};

const al::Event* find(const Station& s, al::Event::Kind k, double after = -1) {
    for (auto& e : s.events)
        if (e.kind == k && e.t >= after) return &e;
    return nullptr;
}

void dump(const Station& s) {
    for (auto& e : s.events)
        std::printf("    %s %9.1f %-6s %s %s\n", s.name.c_str(), e.t, al::kind_name(e.kind), e.peer.c_str(),
                    e.text.c_str());
}

// ---------------------------------------------------------------- cases

struct Handshake {
    bool ok = false;
    double call_end = 0, resp_start = 0, resp_end = 0, ack_start = 0, ack_end = 0;
    double a_linked = 0, b_linked = 0, request = 0;
    al::Lqa a_rx, a_tx, b_rx, b_tx;
    int a_calls = 0;
    bool reply = false;              // A's link holds the reply's start
    double reply_err = 0;            // A's reported reply start less the air's (ms)
    unsigned reply_fec = 0;
    bool reply_lost = false;         // the response's first word was not decoded
    bool reply_played = false;       // the call's end was the player's
};

Handshake handshake(double snr, unsigned seed, bool verbose, Sim** keep = nullptr, bool played = false) {
    auto* sim = new Sim(config("TSA"), config("TSB"), snr, seed);
    Sim& s = *sim;
    s.played_end = played;
    s.run_until(3000);  // both listen first
    Handshake h;
    h.request = s.t;
    s.a.ctl.link("TSB", s.t);
    h.ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); }) ||
           (s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"));
    s.run_until(s.t + 500);
    if (verbose) {
        dump(s.a);
        dump(s.b);
    }
    h.a_calls = 0;
    for (auto& e : s.a.events)
        if (e.kind == al::Event::STATE && e.text == "calling") ++h.a_calls;
    if (h.ok && s.a.tx_spans.size() >= 2 && s.b.tx_spans.size() >= 1) {
        const auto& ca = s.a.tx_spans[s.a.tx_spans.size() - 2];
        const auto& ra = s.b.tx_spans.back();
        const auto& aa = s.a.tx_spans.back();
        h.call_end = ca.second;
        h.resp_start = ra.first;
        h.resp_end = ra.second;
        h.ack_start = aa.first;
        h.ack_end = aa.second;
        auto* la = find(s.a, al::Event::LINKED);
        auto* lb = find(s.b, al::Event::LINKED);
        h.a_linked = la ? la->t : 0;
        h.b_linked = lb ? lb->t : 0;
        if (la) h.a_rx = la->rx, h.a_tx = la->tx;
        if (lb) h.b_rx = lb->rx, h.b_tx = lb->tx;
        const auto& links = s.a.ctl.links();
        if (links.count("TSB") && links.at("TSB").reply) {
            h.reply = true;
            h.reply_err = links.at("TSB").reply->ms - (h.resp_start - h.call_end);
            h.reply_fec = links.at("TSB").reply->fec;
            h.reply_lost = links.at("TSB").reply->first_lost;
            h.reply_played = links.at("TSB").reply->call_end_played;
        }
    }
    if (keep) *keep = sim;
    else delete sim;
    return h;
}

void test_handshake() {
    std::printf("handshake, 10 dB SNR:\n");
    Sim* s = nullptr;
    Handshake h = handshake(10, 1, false, &s);
    CHECK(h.ok, "linked both ways");
    if (!h.ok) {
        dump(s->a);
        dump(s->b);
        delete s;
        return;
    }
    const double turn_b = h.resp_start - h.call_end, turn_a = h.ack_start - h.resp_end;
    std::printf("  request -> A on air %.0f ms (listen before transmit, Twt %.0f ms)\n",
                s->a.tx_spans[0].first - h.request, s->a.ctl.config().twt_ms);
    std::printf("  call %.0f ms, response %.0f ms, acknowledgment %.0f ms on the air\n",
                s->a.tx_spans[0].second - s->a.tx_spans[0].first, h.resp_end - h.resp_start,
                h.ack_end - h.ack_start);
    std::printf("  turnaround B (call end -> response start) %.0f ms, A (response end -> ack start) %.0f ms\n",
                turn_b, turn_a);
    std::printf("  request -> A linked %.0f ms, -> B linked %.0f ms; ack end -> B linked %.0f ms\n",
                h.a_linked - h.request, h.b_linked - h.request, h.b_linked - h.ack_end);
    if (auto* fb = find(s->b, al::Event::FRAME))
        std::printf("  B decoded the call's last word %.0f ms after it ended on the air\n", fb->t - s->a.tx_spans[0].second);
    std::printf("  LQA: A measured B ber %u sinad %u; B measured A ber %u sinad %u (reported each way: "
                "A heard ber %u sinad %u, B heard ber %u sinad %u)\n",
                h.a_rx.ber, h.a_rx.sinad, h.b_rx.ber, h.b_rx.sinad, h.a_tx.ber, h.a_tx.sinad, h.b_tx.ber,
                h.b_tx.sinad);
    // 141 Annex B: Twr, at the caller, from the end of its transmission to the start of the
    // reply: 10 Tw = 1306.7 ms is the largest value it gives. The responder's turnaround is
    // that interval seen from the air (no propagation here).
    CHECK(turn_b <= 10 * al::TW + 1, "B's response starts within Twr (%.0f ms)", turn_b);
    CHECK(turn_a <= 10 * al::TW + 1, "A's acknowledgment starts within Twr (%.0f ms)", turn_a);
    // Redundant word phase: 2 Trw after the frame it answers (Trwp, Annex B), to the word end
    // as decoded: the decoder's latency and the 10 ms step move it by up to 30 ms.
    CHECK(turn_b >= 2 * al::TRW && turn_b - 2 * al::TRW < 30, "B keeps word phase (%.1f ms)", turn_b);
    CHECK(turn_a >= 2 * al::TRW && turn_a - 2 * al::TRW < 30, "A keeps word phase (%.1f ms)", turn_a);
    // The reply's start as A reports it (docs/ale-link.md, "The reply's start"): its first word's
    // decode, less Trw and the known lag, after A's call left the air. Against the air: it reads
    // late by the 10 ms step at most (the word's chunk, and B's on_tx_done at the step's end for
    // A's call: early by as much), and by the demodulator's coarse step past one symbol (2 ms).
    {
        const auto& la = s->a.ctl.links(), &lb = s->b.ctl.links();
        const bool ra = la.count("TSB") && la.at("TSB").reply.has_value();
        CHECK(ra, "A's link (caller) holds the reply's start");
        CHECK(lb.count("TSA") && !lb.at("TSA").reply.has_value(), "B's link (called) holds none");
        CHECK(ra && !la.at("TSB").reply->first_lost, "at 10 dB the response's first word is read");
        if (ra) {
            const auto& r = *la.at("TSB").reply;
            std::printf("  A: B's response started %.1f ms after the call's end (decoded +%.1f, less Trw %.0f and lag %.1f; "
                        "%u corrections); on the air %.1f ms\n",
                        r.ms, r.decoded_ms, al::TRW, r.lag_ms, r.fec, turn_b);
            CHECK(r.ms - turn_b >= -11 && r.ms - turn_b <= 13, "reported %.1f against the air's %.1f ms", r.ms, turn_b);
            CHECK(r.fec > 0 || std::fabs(r.lag_ms - al::DEMOD_COMMIT_MS) < 1e-9, "lag at 8 kHz is the demodulator's (%.1f)",
                  r.lag_ms);
        }
    }
    // Call: TO TSB, TO TSB, CMD LQA, TIS TSA: 4 words; response and ack the same.
    CHECK(std::fabs(s->a.tx_spans[0].second - s->a.tx_spans[0].first - 4 * al::TRW) < 1, "call is 4 words");
    CHECK(h.a_tx.valid() && h.b_tx.valid() && h.a_rx.valid() && h.b_rx.valid(), "LQA both ways");
    CHECK(h.b_tx.ber == h.a_rx.ber && h.b_tx.sinad == h.a_rx.sinad, "B's report of A's ack is A's measurement");
    CHECK(h.a_calls == 1, "one call (%d)", h.a_calls);
    // Release: TO TSB, TO TSB, TWAS TSA.
    Sim& sim = *s;
    const double t_rel = sim.t;
    sim.a.ctl.release("TSB", sim.t);
    sim.run_until(sim.t + 5000);
    auto* ua = find(sim.a, al::Event::UNLINKED, t_rel);
    auto* ub = find(sim.b, al::Event::UNLINKED, t_rel);
    CHECK(ua && ua->text == "released", "A unlinked, released");
    CHECK(ub && ub->text == "terminated by peer (TWAS)", "B unlinked by the TWAS");
    if (ua && ub)
        std::printf("  release -> A unlinked %.0f ms (TWAS frame %.0f ms), -> B unlinked %.0f ms\n", ua->t - t_rel,
                    sim.a.tx_spans.back().second - sim.a.tx_spans.back().first, ub->t - t_rel);
    CHECK(!sim.a.ctl.linked("TSB") && !sim.b.ctl.linked("TSA"), "no link left");
    delete s;
}

void test_absent() {
    std::printf("far station absent:\n");
    Sim s(config("TSA"), config("TSB"), 10, 2);
    s.b.present = false;
    s.run_until(3000);
    const double t0 = s.t;
    s.a.ctl.link("TSB", s.t);
    s.run_until(s.t + 30000, [&] { return find(s.a, al::Event::FAILED) != nullptr; });
    auto* f = find(s.a, al::Event::FAILED);
    CHECK(f != nullptr, "A reports the failure");
    if (!f) return;
    CHECK(f->text == "no response (2 calls)", "reason: %s", f->text.c_str());
    CHECK(s.a.tx_spans.size() == 2, "two calls (%zu)", s.a.tx_spans.size());
    std::printf("  request -> FAILED \"%s\" %.0f ms; calls at %.0f and %.0f ms; last call end -> FAILED %.0f ms "
                "(Twr %.0f + Tdrw %.0f + decode allowance %.0f)\n",
                f->text.c_str(), f->t - t0, s.a.tx_spans[0].first - t0, s.a.tx_spans[1].first - t0,
                f->t - s.a.tx_spans[1].second, s.a.ctl.config().twr_ms, al::TDRW, s.a.ctl.config().end_ms);
    CHECK(std::fabs(f->t - s.a.tx_spans[1].second - (s.a.ctl.config().twr_ms + al::TDRW + s.a.ctl.config().end_ms)) <= 20,
          "fails at Twr + Tdrw + allowance after the last call");
    CHECK(s.a.ctl.state() == al::Controller::Hs::NONE, "A available again");
}

void test_data_twa() {
    Sim s(config("TSA"), config("TSB"), 10, 3);
    s.run_until(3000);
    s.a.ctl.link("TSB", s.t);
    bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); });
    CHECK(ok, "linked for slow data");
    if (!ok) return;
    // One 75L DATA burst, then silence through the DTS pair's retry.
    s.a.ctl.activity("TSB", s.t, 120000);
    s.b.ctl.activity("TSA", s.t, 120000);
    const double deadline = s.t + 120000;
    s.run_until(s.t + 38748);
    CHECK(s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"), "both up at retry");
    CHECK(s.a.ctl.next_deadline() == deadline && s.b.ctl.next_deadline() == deadline, "same data deadline");
    s.a.ctl.activity("TSB", s.t);
    CHECK(s.a.ctl.next_deadline() == s.t + s.a.ctl.config().twa_ms, "ordinary traffic restores default Twa");
    s.b.ctl.tick(deadline);
    CHECK(!s.b.ctl.linked("TSA"), "data Twa expires without traffic");
}

void test_appa_twa() {
    Sim s(config("TSA"), config("TSB"), 10, 3);
    s.run_until(3000);
    s.a.ctl.link("TSB", s.t);
    bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); });
    CHECK(ok, "linked for Appendix A");
    if (!ok) return;
    // #182: Appendix A TX and RX report ACTIVITY once per second, then both go idle.
    for (int i = 0; i <= 60; ++i) {
        s.a.ctl.activity("TSB", s.t);
        s.b.ctl.activity("TSA", s.t);
        if (i < 60) s.run_until(s.t + 1000);
    }
    CHECK(s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"), "Appendix A data keeps both links past Twa");
    const double deadline = s.t + s.a.ctl.config().twa_ms;
    s.run_until(deadline - 1);
    CHECK(s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"), "still linked just before Twa");
    s.a.ctl.tick(deadline);
    s.b.ctl.tick(deadline);
    CHECK(!s.a.ctl.linked("TSB") && !s.b.ctl.linked("TSA"), "idle links drop at Twa");
}

void test_twa() {
    std::printf("wait for activity:\n");
    al::Config ca = config("TSA"), cb = config("TSB");
    ca.twa_ms = cb.twa_ms = 10000;
    Sim s(ca, cb, 10, 3);
    s.run_until(3000);
    s.a.ctl.link("TSB", s.t);
    bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); });
    CHECK(ok, "linked");
    if (!ok) return;
    const double tl = s.t;
    // Activity at A for 15 s keeps A's link; B, with none reported, times out.
    for (int i = 0; i < 15; ++i) {
        s.a.ctl.activity("TSB", s.t);
        s.run_until(s.t + 1000);
    }
    auto* ub = find(s.b, al::Event::UNLINKED, tl);
    CHECK(ub && ub->text == "no activity for Twa", "B unlinked by Twa");
    if (ub) std::printf("  B linked -> unlinked by Twa %.0f ms (Twa %.0f)\n", ub->t - tl, cb.twa_ms);
    // B's courtesy TWAS ends A's link.
    auto* ua = find(s.a, al::Event::UNLINKED, tl);
    CHECK(ua && ua->text == "terminated by peer (TWAS)", "A unlinked by B's TWAS: %s", ua ? ua->text.c_str() : "none");
}

// The hold (HOLD/UNHOLD on the control socket): the station's modem has the radio, so
// nothing of ours keys. A TWAS after Twa waits for the hold to end; a hold asked during our
// own transmission is granted at its end; a call to a held station is not answered; and our
// own call waits Twt after the hold ends.
void test_hold() {
    std::printf("hold for the modem:\n");
    al::Config ca = config("TSA"), cb = config("TSB");
    ca.twa_ms = cb.twa_ms = 10000;
    {
        Sim s(ca, cb, 10, 5);
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); });
        CHECK(ok, "linked");
        if (!ok) return;
        // B's modem takes the radio at once, for 15 s; activity at A keeps A's link.
        const double th = s.t;
        s.b.ctl.hold(s.t);
        const size_t nb = s.b.tx_spans.size();
        for (int i = 0; i < 15; ++i) {
            s.a.ctl.activity("TSB", s.t);
            s.run_until(s.t + 1000);
        }
        auto* hb = find(s.b, al::Event::HELD, th);
        CHECK(hb && hb->t - th < 1, "B held at once (idle)");
        auto* ub = find(s.b, al::Event::UNLINKED, th);
        CHECK(ub && ub->text == "no activity for Twa", "B's Twa ran out while held");
        CHECK(s.b.tx_spans.size() == nb, "B keyed nothing while held (%zu frames)", s.b.tx_spans.size() - nb);
        const double tu = s.t;
        s.b.ctl.unhold(s.t);
        for (int i = 0; i < 5; ++i) {
            s.a.ctl.activity("TSB", s.t);
            s.run_until(s.t + 1000);
        }
        CHECK(s.b.tx_spans.size() == nb + 1 && s.b.tx_spans.back().first >= tu,
              "B's TWAS went after the hold ended (%zu frames)", s.b.tx_spans.size() - nb);
        if (s.b.tx_spans.size() > nb)
            std::printf("  Twa ran out at %.0f ms into the hold; TWAS keyed %.0f ms after the hold ended\n",
                        ub ? ub->t - th : -1.0, s.b.tx_spans.back().first - tu);
        auto* ua = find(s.a, al::Event::UNLINKED, th);
        CHECK(ua && ua->text == "terminated by peer (TWAS)", "A unlinked by B's late TWAS");
        // A hold asked while A transmits (its RELEASE's TWAS... here a new link's call) is
        // granted only when that transmission has left the air.
        s.a.ctl.link("TSB", s.t);
        s.run_until(s.t + 30000, [&] { return !s.a.tx_spans.empty() && s.a.keyed(); });
        CHECK(s.a.keyed(), "A calling");
        const double tq = s.t;
        s.a.ctl.hold(s.t);
        s.run_until(s.t + 30000, [&] { return find(s.a, al::Event::HELD, tq) != nullptr; });
        auto* ha = find(s.a, al::Event::HELD, tq);
        // The handshake runs to its end first: held after the acknowledgment (A linked).
        CHECK(ha && ha->t >= s.a.tx_spans.back().second - 1 && !s.a.keyed(),
              "A held only after its own frames left the air");
        CHECK(s.a.ctl.linked("TSB"), "A's handshake completed before the hold");
        if (ha) std::printf("  hold asked mid-call: granted %.0f ms later, %.0f ms after A's last frame ended\n",
                            ha->t - tq, ha->t - s.a.tx_spans.back().second);
        s.a.ctl.unhold(s.t);
    }
    {
        // A call to a held station is not answered; our own call waits Twt after the hold.
        Sim s(ca, cb, 10, 6);
        s.run_until(3000);
        s.b.ctl.hold(s.t);
        const double th = s.t;
        s.a.ctl.link("TSB", s.t);
        s.b.ctl.link("TSA", s.t);  // B's own request waits for the hold
        s.run_until(s.t + 12000);
        auto* fa = find(s.a, al::Event::FAILED, th);
        CHECK(fa && fa->text == "no response (2 calls)", "A's calls to held B went unanswered");
        CHECK(s.b.tx_spans.empty(), "B keyed nothing while held");
        const double tu = s.t;
        s.b.ctl.unhold(s.t);
        bool ok = s.run_until(s.t + 30000, [&] { return s.b.ctl.linked("TSA") && s.a.ctl.linked("TSB"); });
        CHECK(ok, "B's own request linked after the hold");
        CHECK(!s.b.tx_spans.empty() && s.b.tx_spans[0].first >= tu + cb.twt_ms - 1,
              "B's call waited Twt after the hold (%.0f ms)", s.b.tx_spans.empty() ? -1.0 : s.b.tx_spans[0].first - tu);
    }
    {
        // A hold asked while the far station's frame is on the air (here A's TWAS, as after a
        // RELEASE that followed A's modem) is granted only once that frame has left the air:
        // B's modem would key over it, and B's node cannot hear ALE signalling.
        Sim s(ca, cb, 10, 7);
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); });
        CHECK(ok, "linked");
        if (!ok) return;
        s.run_until(s.t + 3000);
        const size_t na = s.a.tx_spans.size();
        s.a.ctl.release("TSB", s.t);
        s.run_until(s.t + 2000, [&] { return s.a.tx_spans.size() > na; });
        s.run_until(s.t + 300);  // 0.3 s into A's TWAS
        CHECK(s.a.keyed(), "A's TWAS on the air");
        const double tq = s.t;
        s.b.ctl.hold(s.t);
        s.run_until(s.t + 5000, [&] { return find(s.b, al::Event::HELD, tq) != nullptr; });
        auto* hb = find(s.b, al::Event::HELD, tq);
        const double twas_end = s.a.tx_spans.size() > na ? s.a.tx_spans[na].second : -1;
        CHECK(hb && hb->t >= twas_end, "B held only after A's TWAS left the air (held %.0f ms, TWAS end %.0f ms)",
              hb ? hb->t - tq : -1.0, twas_end - tq);
        if (hb) std::printf("  hold asked 0.3 s into the far TWAS: granted %.0f ms after the TWAS ended\n",
                            hb->t - twas_end);
        s.b.ctl.unhold(s.t);
    }
}

void test_amd() {
    std::printf("AMD in a call:\n");
    Sim s(config("TSA"), config("TSB"), 10, 4);
    s.run_until(3000);
    s.a.ctl.link("TSB", s.t, "DE AAM402 TEST AMD");
    s.run_until(s.t + 30000, [&] { return s.b.ctl.linked("TSA"); });
    auto* m = find(s.b, al::Event::AMD);
    CHECK(m && m->text == "DE AAM402 TEST AMD", "B shows the AMD: '%s'", m ? m->text.c_str() : "none");
    CHECK(s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"), "linked");
}

void test_extended() {
    std::printf("extended addresses (two words and five):\n");
    Sim s(config("TESTSTA"), config("TESTSTATIONB15"), 10, 5);
    s.run_until(3000);
    s.a.ctl.link("TESTSTATIONB15", s.t);
    bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TESTSTATIONB15") && s.b.ctl.linked("TESTSTA"); });
    CHECK(ok, "linked with extended addresses");
    if (!ok) {
        dump(s.a);
        dump(s.b);
        return;
    }
    // The response's calling cycle is the caller's extended address twice: its slots counted, the
    // first word read, and the start against the air as in the handshake.
    const auto& l = s.a.ctl.links().at("TESTSTATIONB15");
    CHECK(l.reply && !l.reply->first_lost, "A's link holds the reply's start, first word read");
    if (l.reply && s.a.tx_spans.size() >= 2 && !s.b.tx_spans.empty()) {
        const double air = s.b.tx_spans.back().first - s.a.tx_spans[s.a.tx_spans.size() - 2].second;
        CHECK(l.reply->ms - air >= -11 && l.reply->ms - air <= 13, "reply start %.1f against the air's %.1f ms",
              l.reply->ms, air);
    }
}

void test_busy() {
    std::printf("busy channel:\n");
    al::Config ca = config("TSA");
    ca.busy_max_ms = 10000;
    Sim s(ca, config("TSB"), 10, 6);
    s.run_until(3000);
    // Other traffic, 20 dB over the noise, for 6 s: the call waits, then goes.
    s.int_from = s.t + 500;
    s.int_to = s.t + 6500;
    s.run_until(s.t + 1000);
    const double t0 = s.t;
    s.a.ctl.link("TSB", s.t);
    bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TSB"); });
    CHECK(ok, "linked after the traffic");
    CHECK(!s.a.tx_spans.empty() && s.a.tx_spans[0].first >= s.int_to + ca.twt_ms - 1,
          "first call after the traffic plus Twt (%.0f ms after the traffic ended)",
          s.a.tx_spans.empty() ? -1 : s.a.tx_spans[0].first - s.int_to);
    if (!s.a.tx_spans.empty())
        std::printf("  request at %.0f ms into the traffic; call %.0f ms after it ended\n", t0 - s.int_from,
                    s.a.tx_spans[0].first - s.int_to);
    // Traffic that never stops: the call fails after busy_max_ms.
    Sim s2(ca, config("TSB"), 10, 7);
    s2.run_until(3000);
    s2.int_from = s2.t;
    s2.int_to = s2.t + 60000;
    s2.run_until(s2.t + 500);
    const double t1 = s2.t;
    s2.a.ctl.link("TSB", s2.t);
    s2.run_until(s2.t + 20000, [&] { return find(s2.a, al::Event::FAILED) != nullptr; });
    auto* f = find(s2.a, al::Event::FAILED);
    CHECK(f && f->text == "channel busy", "fails busy");
    CHECK(s2.a.tx_spans.empty(), "never keyed");
    if (f) std::printf("  continuous traffic: FAILED \"%s\" after %.0f ms\n", f->text.c_str(), f->t - t1);
}

// One channel of a round (VISIT; A.5.5.2.3.2, A.5.5.3.1): a full Twt of listening from the request on, whatever
// was heard before it, one call, and busy within the visit's own limit.
void test_visit() {
    std::printf("a visit of a round:\n");
    constexpr double VISIT = 6000, LISTEN = 2000 + al::VISIT_MARGIN_MS;
    const auto ask = [](Sim& s) { s.a.ctl.link("TSB", s.t, "", 0, false, al::aqc::undeclared_resource, false, VISIT); };
    {
        Sim s(config("TSA"), config("TSB"), 10, 41);
        s.report_a_audio = true;
        s.run_until(10000);  // quiet long before the request: that listening does not count
        const double t0 = s.t;
        ask(s);
        CHECK(s.run_until(t0 + 30000, [&] { return s.a.ctl.linked("TSB"); }), "links");
        CHECK(!s.a.tx_spans.empty() && s.a.tx_spans[0].first - t0 >= LISTEN - 1, "listens on the channel first");
    }
    {
        Sim s(config("TSA"), config("TSB"), 10, 42);
        s.report_a_audio = true;
        s.b.present = false;
        s.run_until(10000);
        ask(s);
        s.run_until(s.t + 30000, [&] { return find(s.a, al::Event::FAILED) != nullptr; });
        auto* f = find(s.a, al::Event::FAILED);
        CHECK(f && f->text == "no response (1 call)", "one call, then failed");
        CHECK(s.a.tx_spans.size() == 1, "one call on the air (%zu)", s.a.tx_spans.size());
        // The next plain request is today's: two calls.
        const double t1 = s.t;
        s.a.ctl.link("TSB", s.t);
        s.run_until(s.t + 30000, [&] { return find(s.a, al::Event::FAILED, t1 + 1) != nullptr; });
        CHECK(s.a.tx_spans.size() == 3, "a plain call still makes two (%zu)", s.a.tx_spans.size());
    }
    {
        Sim s(config("TSA"), config("TSB"), 10, 43);
        s.report_a_audio = true;
        s.run_until(10000);
        s.int_from = s.t + 50;  // traffic that the old channel did not have
        s.int_to = s.t + 60000;
        const double t0 = s.t;
        ask(s);
        s.run_until(t0 + 20000, [&] { return find(s.a, al::Event::FAILED) != nullptr; });
        auto* f = find(s.a, al::Event::FAILED);
        CHECK(f && f->text == "channel busy" && f->t - t0 <= VISIT + 20, "busy within the visit's limit");
        CHECK(s.a.tx_spans.empty(), "never keyed over the traffic");
    }
    {
        Sim s(config("TSA"), config("TSB"), 10, 44);  // no audio reported: a stopped feed is not a clear channel
        s.run_until(10000);
        ask(s);
        s.run_until(s.t + 20000, [&] { return find(s.a, al::Event::FAILED) != nullptr; });
        CHECK(find(s.a, al::Event::FAILED) && s.a.tx_spans.empty(), "no audio, no call");
    }
}

// RELEASE of a call that is still listening stops it: one FAILED, nothing keyed, and the next call is its own.
void test_release_listening() {
    std::printf("release while listening:\n");
    al::Config ca = config("TSA");
    ca.busy_max_ms = 10000;
    auto failed = [](const Station& s) {
        int n = 0;
        for (auto& e : s.events) n += e.kind == al::Event::FAILED;
        return n;
    };
    {
        Sim s(ca, config("TSB"), 10, 31);
        s.run_until(3000);
        s.int_from = s.t;
        s.int_to = s.t + 4000;
        s.run_until(s.t + 500);
        s.a.ctl.link("TSB", s.t);
        s.run_until(s.t + 2000);
        s.a.ctl.release("TSB", s.t);
        CHECK(s.a.ctl.state() == al::Controller::Hs::NONE, "no handshake left: %s",
              al::Controller::hs_name(s.a.ctl.state()));
        s.run_until(s.t + 20000);
        CHECK(failed(s.a) == 1, "FAILED once (%d)", failed(s.a));
        CHECK(s.a.tx_spans.empty(), "nothing keyed after the quiet time (%zu)", s.a.tx_spans.size());
    }
    {
        // The same while it listens again for its retry.
        Sim s(ca, config("TSB"), 10, 32);
        s.b.present = false;
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        const bool again = s.run_until(s.t + 30000, [&] {
            return s.a.tx_spans.size() == 1 && s.a.ctl.state() == al::Controller::Hs::LBT;
        });
        CHECK(again, "listening for the retry");
        s.a.ctl.release("TSB", s.t);
        CHECK(s.a.ctl.state() == al::Controller::Hs::NONE, "no handshake left");
        s.run_until(s.t + 20000);
        CHECK(failed(s.a) == 1 && s.a.tx_spans.size() == 1, "FAILED %d, keyed %zu times", failed(s.a),
              s.a.tx_spans.size());
    }
    {
        // A new call to the same station: its own text, after its own listen.
        Sim s(ca, config("TSB"), 10, 33);
        s.run_until(3000);
        s.int_from = s.t;
        s.int_to = s.t + 8000;
        s.run_until(s.t + 500);
        s.a.ctl.link("TSB", s.t, "OLD TEXT");
        s.run_until(s.t + 5500);
        s.a.ctl.release("TSB", s.t);
        s.a.ctl.link("TSB", s.t, "NEW TEXT");
        s.run_until(s.t + 30000);
        int olds = 0, news = 0;
        for (auto& e : s.b.events) {
            if (e.kind != al::Event::AMD) continue;
            olds += e.text.find("OLD") != std::string::npos;
            news += e.text.find("NEW") != std::string::npos;
        }
        CHECK(olds == 0 && news == 1, "B hears only the new text (old %d, new %d)", olds, news);
        CHECK(!s.a.tx_spans.empty() && s.a.tx_spans[0].first >= s.int_to + ca.twt_ms - 1,
              "after the traffic and Twt");
        CHECK(failed(s.a) == 1, "only the released call failed (%d)", failed(s.a));
    }
    {
        // A queued call released does not touch the one listening; the listening one released lets the next start.
        Sim s(ca, config("TSB"), 10, 34);
        s.run_until(3000);
        s.int_from = s.t;
        s.int_to = s.t + 4000;
        s.run_until(s.t + 500);
        s.a.ctl.link("TSC", s.t);
        s.a.ctl.link("TSD", s.t);
        s.a.ctl.release("TSD", s.t);
        CHECK(s.a.ctl.state() == al::Controller::Hs::LBT && s.a.ctl.hs_peer() == "TSC", "TSC still listens");
        s.a.ctl.link("TSB", s.t);
        s.a.ctl.release("TSC", s.t);
        CHECK(s.a.ctl.state() == al::Controller::Hs::LBT && s.a.ctl.hs_peer() == "TSB", "the next call listens");
        CHECK(s.run_until(s.t + 20000, [&] { return s.a.ctl.linked("TSB"); }), "and links");
    }
}

// RELEASE after the call's frame was handed out: the frame plays, then nothing more for that call (no retry, no
// acknowledgment, no link), one FAILED, and the next call is its own. An acknowledgment already on the air is
// followed by the end of the link.
void test_release_handed_out() {
    std::printf("release after the frame is handed out:\n");
    using Hs = al::Controller::Hs;
    auto count = [](const Station& s, al::Event::Kind k) {
        int n = 0;
        for (auto& e : s.events) n += e.kind == k;
        return n;
    };
    // Released when A is in `when`, with B there or not.
    struct Case {
        const char* what;
        Hs when;
        bool on_air, b_there;
        size_t a_frames;
    };
    const Case cases[] = {{"call on the air", Hs::CALL_TX, true, true, 1},
                          {"call on the air, nobody there", Hs::CALL_TX, true, false, 1},
                          {"awaiting the response", Hs::WAIT_RESPONSE, false, true, 1},
                          {"acknowledgment waiting to be keyed", Hs::ACK_TX, false, true, 1},
                          {"acknowledgment on the air", Hs::ACK_TX, true, true, 3}};
    unsigned seed = 40;
    for (const auto& c : cases) {
        Sim s(config("TSA"), config("TSB"), 10, ++seed);
        s.b.present = c.b_there;
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        const bool there = s.run_until(s.t + 30000, [&] { return s.a.ctl.state() == c.when && s.a.keyed() == c.on_air; });
        CHECK(there, "%s: reached", c.what);
        s.a.ctl.release("TSB", s.t);
        CHECK(s.a.ctl.state() == Hs::NONE, "%s: no handshake left", c.what);
        s.run_until(s.t + 25000);
        CHECK(s.a.tx_spans.size() == c.a_frames, "%s: A keyed %zu, want %zu", c.what, s.a.tx_spans.size(), c.a_frames);
        CHECK(count(s.a, al::Event::FAILED) == 1 && count(s.a, al::Event::LINKED) == 0 &&
              count(s.a, al::Event::UNLINKED) == 0, "%s: FAILED %d, LINKED %d, UNLINKED %d", c.what,
              count(s.a, al::Event::FAILED), count(s.a, al::Event::LINKED), count(s.a, al::Event::UNLINKED));
        CHECK(!s.a.ctl.linked("TSB") && !s.b.ctl.linked("TSA"), "%s: no link is left", c.what);
    }
    {
        // A new call to the same station, asked while the released one is on the air: its own text and scan.
        al::Config ca = config("TSA");
        Sim s(ca, config("TSB"), 10, 51);
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t, "OLD TEXT");
        s.run_until(s.t + 30000, [&] { return s.a.keyed(); });
        s.a.ctl.release("TSB", s.t);
        s.a.ctl.link("TSB", s.t, "NEW TEXT", 784);
        CHECK(s.run_until(s.t + 40000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); }), "links");
        s.run_until(s.t + 500);
        std::string last_amd;
        int olds = 0;
        for (auto& e : s.b.events)
            if (e.kind == al::Event::AMD) {
                last_amd = e.text;
                olds += e.text.find("OLD") != std::string::npos;
            }
        CHECK(olds == 1 && last_amd.find("NEW") != std::string::npos, "old once (%d), then new (%s)", olds,
              last_amd.c_str());
        CHECK(s.a.tx_spans.size() == 3, "old call, new call, acknowledgment (%zu)", s.a.tx_spans.size());
        if (s.a.tx_spans.size() == 3) {
            CHECK(s.a.tx_spans[1].first - s.a.tx_spans[0].second >= ca.twt_ms - 1, "its own listening time");
            CHECK(s.a.tx_spans[1].second - s.a.tx_spans[1].first >
                  s.a.tx_spans[0].second - s.a.tx_spans[0].first + 700, "its own scan time");
        }
        CHECK(count(s.a, al::Event::FAILED) == 1 && count(s.a, al::Event::LINKED) == 1, "one FAILED, one LINKED");
    }
    {
        // TXFAIL for the released call's frame: nothing more is said of it, and the queued call starts.
        al::Controller ctl(config("TSA"));
        double t = 0;
        auto step = [&] {
            t += 10;
            ctl.tick(t);
        };
        ctl.link("TSB", t);
        bool keyed = false;
        while (t < 10000 && !keyed) {
            step();
            keyed = ctl.take_tx(t).has_value();
        }
        CHECK(keyed, "the call is handed out");
        ctl.release("TSB", t);
        ctl.link("TSC", t);
        CHECK(ctl.state() == Hs::NONE, "waits for the frame's end");
        ctl.take_events();
        ctl.on_tx_failed(t, "no claim");
        int failed = 0;
        for (auto& e : ctl.take_events()) failed += e.kind == al::Event::FAILED;
        CHECK(failed == 0, "no second FAILED");
        CHECK(ctl.state() == Hs::LBT && ctl.hs_peer() == "TSC", "the next call listens");
    }
}

// The controller says when a frame is arriving, and stops saying it once the frame has ended.
// (A template, so that the file builds against a controller without receiving(), where this is skipped.)
template <class C>
auto arriving(const C& c, int) -> decltype(c.receiving()) { return c.receiving(); }
template <class C>
bool arriving(const C&, long) { return false; }
template <class C, class = void>
struct has_receiving : std::false_type {};
template <class C>
struct has_receiving<C, std::void_t<decltype(std::declval<const C&>().receiving())>> : std::true_type {};

void test_frame_arriving() {
    std::printf("a frame arriving:\n");
    Sim s(config("TSA"), config("TSB"), 10, 14);
    s.run_until(3000);
    if (!has_receiving<al::Controller>::value) return;
    CHECK(!arriving(s.b.ctl, 0), "nothing arriving on a quiet channel");
    s.a.ctl.link("TSB", s.t);
    CHECK(s.run_until(20000, [&] { return arriving(s.b.ctl, 0); }), "A's call is arriving at B");
    CHECK(s.run_until(40000, [&] { return s.a.ctl.linked("TSB") && !arriving(s.b.ctl, 0); }), "the frame ends");
}

// The floor after our own key (listen before transmit, A.5.4.7; docs/ale-link.md, "Listen before
// transmit and the floor"). The receive audio's shape is the one Gangleri's FT-897D gave on
// choice 6, 2026-12-01 (levels in dB of block power): the channel's noise at 45.5, our key's
// onset 1 to 3 blocks at 31 to 39 with too few zero samples to be skipped, the key itself near
// 23 with many (skipped as muted), and the far station's 110A 8.5 dB over the noise. A floor
// that followed the onset down read plain noise busy for up to 21 s after each key, so the
// station's modem got no HELD (its receipts refused at the controller's 10 s wait). Both ways:
// clear after our key reads clear, and a far burst after our key reads busy.
struct FloorRun {
    al::Level level{4.0};
    al::Controller ctl;
    std::mt19937 rng{11};
    std::normal_distribution<double> n01{0.0, 1.0};
    double t = 0, phase = 0;
    std::vector<std::pair<double, bool>> busy;  // (t, busy) per 10 ms step
    FloorRun() : ctl(config("TSB"), 0) {}

    static double rms_of(double db) { return std::sqrt(std::pow(10.0, db / 10.0)); }
    // ms of audio: kind 0 noise at db, 1 the onset (a square wave at db: no sample near zero),
    // 2 the muted key (noise at db: many near zero), 3 110A (8-PSK at 1800 Hz, 2400 baud, at db
    // over noise at noise_db), 4 ALE tones (8 tones 750 to 2500 Hz, 8 ms each, the same).
    void run(double ms, int kind, double db, double noise_db = 45.5) {
        const int steps = int(ms / 10);
        for (int k = 0; k < steps; ++k) {
            int16_t x[STEP];
            for (int i = 0; i < STEP; ++i) {
                const double n = (t * 8) + i;  // sample index
                double v = 0;
                if (kind == 0 || kind == 2) v = rms_of(db) * n01(rng);
                else if (kind == 1) v = (int(n) % 2 ? 1 : -1) * rms_of(db);
                else if (kind == 3) {
                    if (int(n) % 3 == 0 && i % 3 == 0) phase = (rng() % 8) * M_PI / 4;  // 2400 sym/s at 8 kHz
                    v = std::sqrt(2.0) * rms_of(db) * std::cos(2 * M_PI * 1800 * n / 8000 + phase) + rms_of(noise_db) * n01(rng);
                } else if (kind == 4) {
                    static const double tones[8] = {750, 1000, 1250, 1500, 1750, 2000, 2250, 2500};
                    const double f = tones[(int(n) / 64 * 2654435761u >> 7) % 8];
                    phase += 2 * M_PI * f / 8000;
                    v = std::sqrt(2.0) * rms_of(db) * std::sin(phase) + rms_of(noise_db) * n01(rng);
                }
                x[i] = int16_t(std::clamp(std::lround(v), -32768L, 32767L));
            }
            t += 10;
            level.push(x, STEP, t);
            ctl.set_busy(level.busy(t), t);
            ctl.tick(t);
            busy.push_back({t, level.busy(t)});
        }
    }
    // Our key as the radio gives it: the onset, the muted key, the unmute.
    void key(double ms) {
        run(300, 1, 31.4);
        run(ms, 2, 23.0);
        run(200, 1, 35.6);
    }
    double busy_ms(double from, double to) const {
        double n = 0;
        for (auto& [x, b] : busy)
            if (x > from && x <= to && b) n += 10;
        return n;
    }
};

void test_floor_after_key() {
    std::printf("the floor after our own key:\n");
    {
        FloorRun r;
        r.run(5000, 0, 55.0);
        const double before = r.level.floor_db();
        r.level.local_tx(true, r.t, true);
        r.run(2000, 1, 45.0);
        r.level.local_tx(false, r.t, true);
        r.run(1500, 1, 45.0);  // LOCAL-TX OFF precedes TXDONE by more than a settling window.
        const double end = r.t;
        r.level.local_tx(false, end);  // TXDONE
        FloorRun peer = r;
        peer.run(100, 4, 68.0, 55.0);
        CHECK(peer.level.busy(peer.t), "peer in first block after TXDONE reads busy");
        r.run(250, 1, 45.0);
        r.run(100, 0, 55.0);
        CHECK(r.busy_ms(end, r.t) == 0, "quiet immediately after TXDONE");
        CHECK(r.level.floor_db() == before, "late plateau held the floor");
        r.run(1000, 1, 45.0);
        CHECK(r.level.floor_db() < before - 9, "learning resumes after recovery");
    }
    {
        FloorRun r;
        r.run(5000, 0, 55.0);
        const double before = r.level.floor_db();
        const double start = r.t;
        r.level.local_tx(true, r.t);
        r.run(4000, 0, 45.0);  // Unmuted self-transmit audio, 10 dB below the channel.
        r.level.local_tx(false, r.t);
        const double end = r.t;
        r.run(1000, 0, 55.0);
        CHECK(!r.level.span(start, end), "self-transmit blocks are excluded from frame levels");
        CHECK(std::fabs(r.level.floor_db() - before) < 1.5, "radio-head key held the floor");
        CHECK(r.busy_ms(end + 300, r.t) == 0, "radio-head channel clear within the hang");
    }
    {
        // Clear after our key reads clear: noise, our 4 s key, noise. A hold asked 0.5 s after the
        // key is granted at once.
        FloorRun r;
        r.run(5000, 0, 45.5);
        const double fl0 = r.level.floor_db();
        r.key(4000);
        const double t_end = r.t;
        r.run(500, 0, 45.5);
        const double th = r.t;
        r.ctl.hold(r.t);
        r.run(10000, 0, 45.5);
        auto evs = r.ctl.take_events();
        const al::Event* held = nullptr;
        for (auto& e : evs)
            if (e.kind == al::Event::HELD) held = &e;
        CHECK(std::fabs(r.level.floor_db() - fl0) < 1.5, "floor held at the noise (%.1f, before the key %.1f)",
              r.level.floor_db(), fl0);
        CHECK(r.busy_ms(t_end + 400, t_end + 10500) == 0, "clear after the key: %.0f ms read busy",
              r.busy_ms(t_end + 400, t_end + 10500));
        CHECK(held && held->t - th < 50, "HELD at once after the key (%.0f ms)", held ? held->t - th : -1.0);
        std::printf("  after a 4 s key: %.0f ms busy in the 10 s after it, floor %.1f dB (noise 45.5 dB)\n",
                    r.busy_ms(t_end + 400, t_end + 10500), r.level.floor_db());
    }
    for (int kind : {3, 4}) {
        // A far burst after our key reads busy: 110A (7.5 s, a message) or ALE tones (4 s, a
        // frame), 8.5 dB over the noise, starting 0.2 s after the unmute. No HELD until it ends.
        const char* what = kind == 3 ? "110A" : "ALE tones";
        const double len = kind == 3 ? 7500 : 4000;
        FloorRun r;
        r.run(5000, 0, 45.5);
        r.key(4000);
        r.run(200, 0, 45.5);
        const double tb = r.t;
        r.run(300, kind, 45.5 + 8.5 - 0.6);  // 0.6 dB: the noise's share of the 8.5 dB total
        r.ctl.hold(r.t);                     // the modem asks 0.3 s into the far burst
        r.run(len - 300, kind, 45.5 + 8.5 - 0.6);
        const double te = r.t;
        const auto sp = r.level.span(tb + 100, te - 100);
        r.run(3000, 0, 45.5);
        auto evs = r.ctl.take_events();
        const al::Event* held = nullptr;
        for (auto& e : evs)
            if (e.kind == al::Event::HELD) held = &e;
        CHECK(r.busy_ms(tb + 200, te) >= len - 200, "%s after the key reads busy throughout (%.0f of %.0f ms)", what,
              r.busy_ms(tb + 200, te), len - 200);
        CHECK(held && held->t >= te, "%s: HELD only after the burst ended (%.0f ms after)", what,
              held ? held->t - te : -1.0);
        CHECK(sp && std::fabs(sp->over_db - 8.5) < 1.5, "%s: span reads it %.1f dB over the floor (8.5)", what,
              sp ? sp->over_db : -99.0);
        if (sp)
            std::printf("  %s after the key: busy %.0f of %.0f ms; %.1f dB over the floor (%.1f, %d blocks)\n", what,
                        r.busy_ms(tb + 200, te), len - 200, sp->over_db, sp->floor_db, sp->blocks);
    }
    {
        // A quieter channel that lasts is still followed down: the noise falls 7 dB for 3 s (from 55
        // dB: noise much under 45 dB reads muted by the zero-sample test, as before this change).
        FloorRun r;
        r.run(5000, 0, 55.0);
        r.run(3000, 0, 48.0);
        CHECK(std::fabs(r.level.floor_db() - 48.0) < 1.5, "floor followed a lasting quieter channel (%.1f)",
              r.level.floor_db());
        // and a single low block is not: one 100 ms dip of 15 dB
        r.run(3000, 0, 48.0);
        const double before = r.level.floor_db();
        r.run(100, 1, 33.0);
        r.run(2000, 0, 48.0);
        CHECK(r.level.floor_db() >= before - 0.5, "one low block did not drag the floor (%.1f, before %.1f)",
              r.level.floor_db(), before);
    }
}

void test_crossed() {
    std::printf("both call at once:\n");
    Sim s(config("TSA"), config("TSB"), 10, 8);
    s.run_until(3000);
    s.a.ctl.link("TSB", s.t);
    s.b.ctl.link("TSA", s.t);
    bool ok = s.run_until(s.t + 60000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); });
    CHECK(ok, "linked in the end");
    if (!ok) {
        dump(s.a);
        dump(s.b);
    }
}

void sweep(bool quick) {
    const double snrs[] = {10, 0, -3, -6, -9};
    const int n = quick ? 5 : 20;
    std::printf("handshake success by SNR (3 kHz), %d trials each:\n", n);
    for (double snr : snrs) {
        int ok = 0, calls = 0, replies = 0, corrected = 0, lost = 0;
        double setup = 0, err_lo = 1e9, err_hi = -1e9;
        for (int k = 0; k < n; ++k) {
            Handshake h = handshake(snr, 100 + k, false);
            if (h.ok) {
                ++ok;
                setup += h.a_linked - h.request;
                // The reply's start, reported against the air (docs/ale-link.md, "The reply's start"):
                // never early by more than the 10 ms step; late by the step and, on a corrected first
                // word, the demodulator's lag that is not taken off (at most two symbols more). A first
                // word not decoded is flagged, and reads late by Trw a word lost, never early.
                CHECK(h.reply, "A's link holds the reply's start at %.0f dB, seed %d", snr, 100 + k);
                if (h.reply && h.reply_lost) {
                    ++lost;
                    CHECK(h.reply_err >= al::TRW - 11, "a lost first word reads late: %+.1f ms at %.0f dB, seed %d",
                          h.reply_err, snr, 100 + k);
                } else if (h.reply) {
                    ++replies;
                    corrected += h.reply_fec > 0;
                    err_lo = std::min(err_lo, h.reply_err);
                    err_hi = std::max(err_hi, h.reply_err);
                    CHECK(h.reply_err >= -11 && h.reply_err <= (h.reply_fec ? 13 + 2 * 8 : 13),
                          "reply start against the air %+.1f ms (%u corrections) at %.0f dB, seed %d", h.reply_err,
                          h.reply_fec, snr, 100 + k);
                }
            }
            calls += h.a_calls;
        }
        std::printf("  %5.0f dB: %2d/%d linked, mean request -> A linked %.0f ms, calls %d", snr, ok, n,
                    ok ? setup / ok : 0.0, calls);
        if (replies)
            std::printf("; reply start against the air %+.1f to %+.1f ms (%d of %d first words corrected)", err_lo,
                        err_hi, corrected, replies);
        if (lost) std::printf("; %d with the first word lost, flagged", lost);
        std::printf("\n");
        if (snr >= 0) CHECK(ok == n, "every handshake links at %.0f dB", snr);
    }
}

// The reply's start with the call's end as its player's (TXDONE end=, exact here): it never reads early
// by more than DECODE_EARLY_MS, the one early term left (docs/ale-link.md, "The reply's start"), and
// late by the 10 ms chunk and the demodulator's coarse step at most, unless a term named on it applies.
void test_reply_played(bool quick) {
    std::printf("reply start, the call's end as its player's:\n");
    const int n = quick ? 5 : 20;
    for (double snr : {10.0, 0.0, -3.0, -6.0}) {
        double lo = 1e9, hi = -1e9;
        int got = 0, flagged = 0;
        for (int k = 0; k < n; ++k) {
            Handshake h = handshake(snr, 200 + k, false, nullptr, true);
            if (!h.ok) continue;
            CHECK(h.reply && h.reply_played, "the call's end was the player's at %.0f dB, seed %d", snr, 200 + k);
            if (!h.reply) continue;
            CHECK(h.reply_err >= -al::DECODE_EARLY_MS, "never early by more than %.0f ms: %+.1f at %.0f dB, seed %d",
                  al::DECODE_EARLY_MS, h.reply_err, snr, 200 + k);
            if (h.reply_lost || h.reply_fec) {
                ++flagged;
                continue;
            }
            ++got;
            lo = std::min(lo, h.reply_err);
            hi = std::max(hi, h.reply_err);
            CHECK(h.reply_err <= 12, "late by the chunk and a coarse step at most: %+.1f at %.0f dB, seed %d", h.reply_err,
                  snr, 200 + k);
        }
        std::printf("  %5.0f dB: against the air %+.1f to %+.1f ms over %d, %d more with a named late term\n", snr, lo, hi,
                    got, flagged);
    }
}

}  // namespace


// A frame the station controller does not key (--tx-dir, TXFAIL): nothing goes on the air, the
// handshake fails at once with the controller's reason, and it is not tried again.
void test_not_keyed() {
    std::printf("frames not keyed:\n");
    {
        Sim s(config("TSA"), config("TSB"), 10, 7);
        s.a.refuse = "refused by the gates";
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        s.run_until(s.t + 15000, [&] { return find(s.a, al::Event::FAILED) != nullptr; });
        auto* f = find(s.a, al::Event::FAILED);
        CHECK(f && f->text == "not keyed: refused by the gates", "A's call: %s", f ? f->text.c_str() : "none");
        CHECK(s.a.refused == 1 && s.a.tx_spans.empty(), "one call refused, none on the air (%d)", s.a.refused);
        CHECK(!find(s.b, al::Event::CALLED), "B heard no call");
        CHECK(s.a.ctl.state() == al::Controller::Hs::NONE, "A available again");
    }
    {
        Sim s(config("TSA"), config("TSB"), 10, 8);
        s.b.refuse = "no standing grant";
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        s.run_until(s.t + 30000, [&] { return find(s.a, al::Event::FAILED) != nullptr; });
        auto* fb = find(s.b, al::Event::FAILED);
        auto* fa = find(s.a, al::Event::FAILED);
        CHECK(find(s.b, al::Event::CALLED) != nullptr, "B heard the call");
        CHECK(fb && fb->text == "not keyed: no standing grant", "B's answer: %s", fb ? fb->text.c_str() : "none");
        CHECK(s.b.tx_spans.empty(), "B keyed nothing");
        CHECK(fa && fa->text == "no response (2 calls)", "A: %s", fa ? fa->text.c_str() : "none");
        CHECK(!s.a.ctl.linked("TSB") && !s.b.ctl.linked("TSA"), "no link");
    }
    {
        Sim s(config("TSA"), config("TSB"), 10, 9);
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        const bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); });
        CHECK(ok, "linked");
        // CALLED carries the call's end as B decoded it: its last word's decode, a commit past the word's end on
        // the air, less the decoder's half-symbol alignment, plus its 10 ms chunk.
        auto* cb = find(s.b, al::Event::CALLED);
        const double d = cb && !s.a.tx_spans.empty() ? cb->t - s.a.tx_spans[0].second : 1e9;
        CHECK(d >= -al::DECODE_EARLY_MS && d <= 30, "B's CALLED at the call's decoded end: %+.1f ms after it", d);
        const double tl = s.t;
        const size_t spans = s.a.tx_spans.size();
        s.a.refuse = "EMCON is on";
        s.a.ctl.release("TSB", s.t);
        s.run_until(s.t + 3000);
        auto* u = find(s.a, al::Event::UNLINKED, tl);
        CHECK(u && u->text == "released (the end of the link was not transmitted: EMCON is on)", "A: %s", u ? u->text.c_str() : "none");
        CHECK(s.a.tx_spans.size() == spans, "no TWAS on the air");
        CHECK(s.b.ctl.linked("TSA"), "B keeps the link until its Twa");
    }
}

// A scanning called station (MIL-STD-188-141B A.5.5.3.1, A.5.5.3.2): B's receiver reaches the channel
// only partway through A's scanning call, as a scanner arriving on it during its scan period Ts would.
// A's call opens with Tsc of the first address word (TO preamble), then the leading call; B reads the
// rest of the frame, answers, and the two link. Then the far station absent: the wait is Twrt = Twr + Tt.
void test_scanning_call() {
    std::printf("scanning call (Tsc, a station arriving during it, Twrt):\n");
    const double tsc = 9 * 2 * al::TRW;  // 2 Trw for each of 9 scanned channels (A.5.5.3.1)
    Sim s(config("TESTSTA"), config("TESTSTB"), 10, 7);
    s.b.present = false;
    s.run_until(3000);
    const double asked = s.t;
    s.a.ctl.link("TESTSTB", s.t, "", tsc);
    s.run_until(asked + 4000);  // B arrives 4 s into A's call: inside Tsc, past its start
    CHECK(!s.a.tx_spans.empty() && s.a.tx_spans[0].first < s.t, "A's call is on the air when B arrives");
    s.b.present = true;
    bool ok = s.run_until(s.t + 30000, [&] { return s.a.ctl.linked("TESTSTB") && s.b.ctl.linked("TESTSTA"); });
    CHECK(ok, "linked though B arrived during the scanning call");
    if (!ok) {
        dump(s.a);
        dump(s.b);
        return;
    }
    // The call: ceil(Tsc / Trw) scanning words, the leading call (B's whole address, twice), CMD LQA, and
    // the conclusion with A's whole address: Tcc = Tsc + Tlc (Table A-XV).
    const double call_ms = s.a.tx_spans[0].second - s.a.tx_spans[0].first;
    const double want = (std::ceil(tsc / al::TRW - 1e-9) + 2 * al::address_words(al::PreambleType::TO, "TESTSTB").size() +
                         1 + al::address_words(al::PreambleType::TIS, "TESTSTA").size()) * al::TRW;
    CHECK(std::fabs(call_ms - want) < 20, "the call is %.0f ms, Tsc %.0f + Tlc + LQA + TIS = %.0f ms", call_ms, tsc, want);
    CHECK(call_ms >= tsc, "the call covers Tsc");
    auto* c = find(s.b, al::Event::CALLED);
    CHECK(c != nullptr, "B reports the call (CALLED)");

    std::printf("scanning call, far station absent: FAILED after Twrt + Tdrw:\n");
    al::Config ca = config("TSA");
    Sim f(ca, config("TSB"), 10, 8);
    f.b.present = false;
    f.run_until(3000);
    f.a.ctl.link("TSB", f.t, "", 4 * 2 * al::TRW);
    bool failed = f.run_until(f.t + 60000, [&] { return find(f.a, al::Event::FAILED) != nullptr; });
    CHECK(failed, "A's attempt fails");
    if (failed && !f.a.tx_spans.empty()) {
        const double after = find(f.a, al::Event::FAILED)->t - f.a.tx_spans.back().second;
        const double want_ms = ca.twr_ms + ca.tt_ms + al::TDRW + ca.end_ms;
        CHECK(after >= want_ms - 1 && after <= want_ms + 20, "FAILED %.0f ms after the last call, Twrt + Tdrw + end = %.0f",
              after, want_ms);
        CHECK(f.a.tx_spans.size() == 2, "two calls, each with its scanning call (%zu)", f.a.tx_spans.size());
    }

    std::printf("SCAN 0 is a single-channel call:\n");
    Sim z(config("TSA"), config("TSB"), 10, 9);
    z.run_until(3000);
    z.a.ctl.link("TSB", z.t, "", 0);
    z.run_until(z.t + 30000, [&] { return z.a.ctl.linked("TSB"); });
    CHECK(!z.a.tx_spans.empty() && std::fabs(z.a.tx_spans[0].second - z.a.tx_spans[0].first - 4 * al::TRW) < 20,
          "the call is four words (no Tsc)");
}

static void test_reply_during_feed_stall() {
    std::printf("an in-window response delayed in the audio feed:\n");
    const auto ca = config("TSA");
    Sim s(ca, config("TSB"), 20, 35);
    s.run_until(3000);
    s.a.ctl.link("TSB", s.t);
    if (!s.run_until(s.t + 10000, [&] { return s.a.ctl.last_tx_end() > 0; })) {
        CHECK(false, "the caller finished its first call");
        return;
    }
    const double call_end = s.a.ctl.last_tx_end();
    const double deadline = call_end + ca.twr_ms + al::TDRW + ca.end_ms;
    s.a.ctl.heard(s.t);
    s.report_a_audio = true;
    const auto backstop = s.a.ctl.next_deadline();
    CHECK(backstop && std::fabs(*backstop - deadline - al::FEED_STALL_MS) < 1,
          "a stalled feed retains the original deadline plus its bounded backstop");
    s.a_feed_resume = deadline + 150;
    CHECK(s.run_until(deadline + 10000, [&] { return s.a.ctl.linked("TSB"); }),
          "the reply in the buffered audio completes the link");
    CHECK(s.a.tx_spans.size() == 2, "one call and its acknowledgment, no retry (%zu transmissions)",
          s.a.tx_spans.size());
}

static void test_aqc_handshake() {
    for (bool reverse : {false, true}) {
        auto ca = config("UNITA"), cb = config("UNITB");
        ca.aqc_enabled = cb.aqc_enabled = true;
        Sim sim(ca, cb, 32, 37);
        auto& caller = reverse ? sim.b : sim.a;
        auto& answer = reverse ? sim.a : sim.b;
        const auto& from = caller.ctl.config().self;
        const auto& to = answer.ctl.config().self;
        caller.ctl.link(to, sim.t, "", 0, true);
        CHECK(sim.run_until(12000, [&] { return caller.ctl.linked(to) && answer.ctl.linked(from); }),
              "AQC data reaches the link controller in both directions");
        CHECK(caller.tx_spans.size() == 2 && answer.tx_spans.size() == 1,
              "AQC uses exactly three legs");
        if (caller.tx_spans.size() == 2 && answer.tx_spans.size() == 1) {
            auto words = [](const auto& item) { return std::lround((item.second - item.first) / al::TRW); };
            CHECK(words(caller.tx_spans.front()) == 4 && words(answer.tx_spans.front()) == 4 &&
                  words(caller.tx_spans.back()) == 2, "AQC call, response and bare conclusion lengths");
            const auto response_delay = answer.tx_spans.front().first - caller.tx_spans.front().second;
            const auto acknowledge_delay = caller.tx_spans.back().first - answer.tx_spans.front().second;
            // The callback reports the end of its audio block. TX starts
            // on a later simulation step, after the demodulator commits.
            const auto slack = 2 * STEP / 8.0 + al::DEMOD_COMMIT_MS;
            CHECK(std::fabs(response_delay - al::TRW) <= slack && std::fabs(acknowledge_delay - al::TRW) <= slack,
                  "AQC replies use the first word boundary after the frame, got %.1f / %.1f ms",
                  response_delay, acknowledge_delay);
        }
        caller.ctl.release(to, sim.t);
        CHECK(sim.run_until(sim.t + 6000, [&] { return !caller.ctl.linked(to) && !answer.ctl.linked(from); }),
              "AQC directed termination releases both peers");
        CHECK(caller.tx_spans.size() == 3 && answer.tx_spans.size() == 1,
              "termination gets no radio response");
        if (caller.tx_spans.size() == 3)
            CHECK(std::lround((caller.tx_spans.back().second - caller.tx_spans.back().first) / al::TRW) == 4,
                  "directed termination carries the destination and INLINK source");
    }
    auto ca = config("UNITA"), cb = config("UNITB");
    cb.aqc_enabled = true;
    Sim baseline(ca, cb, 32, 38);
    baseline.a.ctl.link("UNITB", baseline.t);
    CHECK(baseline.run_until(20000, [&] { return baseline.a.ctl.linked("UNITB") && baseline.b.ctl.linked("UNITA"); }),
          "the AQC receiver still answers a baseline call");
}

static void test_deferral_logs(al::Controller queued, double now) {
    al::Level level(4);
    std::vector<int16_t> block(800, 10);
    level.push(block.data(), block.size(), now);
    std::vector<std::string> lines;
    queued.diagnostic = [&](const std::string& line, bool readings) {
        lines.push_back(readings ? line + " " + level.readings() : line);
    };
    queued.dial_changed(0);
    CHECK(lines.size() == 1 && lines.front() == "dial changed level=20.0 floor=20.0 over=0.0 busy_db=4.0",
          "dial change records the detector snapshot");
    lines.clear();
    queued.set_busy(true, now);
    queued.take_tx(now);
    queued.take_tx(now + 10);
    CHECK(lines.size() == 1 && lines.front() ==
          "tx deferred state=channel-offer level_busy=1 frame=0 tx_out=0 held=0 level=20.0 floor=20.0 over=0.0 busy_db=4.0",
          "one busy snapshot even while the quiet timer is running");
    auto expired = queued;
    queued.set_busy(false, now + 20);
    queued.take_tx(now + 2500);
    CHECK(lines.size() == 2 && lines.back() ==
          "tx deferral ended state=channel-offer outcome=keyed duration_ms=2500.0",
          "the keyed frame reports the entire wait");
    expired.tick(now + 60000);
    CHECK(lines.size() == 3 && lines.back() ==
          "tx deferral ended state=channel-offer outcome=expired duration_ms=60000.0",
          "an expired frame closes the wait once");
}

static void test_aqc_follow_on() {
    for (int outcome : {1, 2, 0, -1}) {
        auto ca = config("UNITA"), cb = config("UNITB");
        ca.aqc_enabled = cb.aqc_enabled = true;
        Sim sim(ca, cb, 32, 37);
        const bool reverse = outcome % 2 == 0;
        auto& caller = reverse ? sim.b : sim.a;
        auto& answer = reverse ? sim.a : sim.b;
        const auto from = caller.ctl.config().self;
        const auto to = answer.ctl.config().self;
        CHECK(!caller.ctl.offer_channel(to, {1, 2, false, true}, sim.t), "a channel offer requires a link");
        caller.ctl.link(to, sim.t, "", 0, true);
        if (!sim.run_until(12000, [&] { return caller.ctl.linked(to) && answer.ctl.linked(from); })) {
            CHECK(false, "AQC link established");
            continue;
        }
        CHECK(caller.ctl.offer_channel(to, {1, 2, false, true}, sim.t), "offer sent on the current link");
        CHECK(!caller.ctl.offer_channel(to, {2, 1, true, false}, sim.t), "one exchange may be pending");
        if (outcome == 1) test_deferral_logs(caller.ctl, sim.t);
        if (!sim.run_until(sim.t + 6000, [&] { return find(answer, al::Event::CHANNEL_OFFER); })) {
            CHECK(false, "peer receives the channel offer");
            continue;
        }
        const auto* proposal = find(answer, al::Event::CHANNEL_OFFER);
        CHECK(proposal->peer == from && proposal->text == "1 2 USB LSB", "peer receives the channel definition");
        CHECK(!answer.ctl.reply_channel(to, true, sim.t), "an unrelated peer cannot be acknowledged");
        const double offer_end = proposal->t;
        // A controller decision after the last whole Trw still falls inside Twr.
        if (outcome == 2) sim.run_until(offer_end + 3 * al::TRW + 10);
        if (outcome >= 0) {
            CHECK(answer.ctl.reply_channel(from, outcome > 0, sim.t), "reply to pending channel offer");
            CHECK(!answer.ctl.reply_channel(from, true, sim.t), "the same offer cannot be answered twice");
            // Hold the called radio busy until just inside Twr. Both reply words
            // arrive in time, but the receiver still needs its frame-end wait.
            const double clear = offer_end + answer.ctl.config().twr_ms - 30;
            while (sim.t < clear) {
                answer.ctl.set_busy(true, sim.t);
                sim.step();
            }
            CHECK(sim.run_until(sim.t + 2000, [&] { return find(answer, al::Event::CHANNEL_RESULT); }),
                  "called radio finishes its reply");
        }
        CHECK(sim.run_until(sim.t + 6000, [&] { return find(caller, al::Event::CHANNEL_RESULT); }),
              "caller gets a bounded outcome");
        const auto* result = find(caller, al::Event::CHANNEL_RESULT);
        const char* expected = outcome > 0 ? "accepted" : outcome == 0 ? "rejected" : "no reply";
        CHECK(result && result->peer == to && result->text == expected, "caller sees %s", expected);
        if (outcome < 0) {
            const auto* expiry = find(answer, al::Event::CHANNEL_RESULT);
            CHECK(expiry && expiry->text == "expired: no controller decision", "missing decision has a reason");
        }
        if (!result || result->text != "accepted") continue;

        // Use a different simulated traffic channel. Only the relay's
        // channel assignment changes; both ends still use real ALE audio.
        const double confirmation = sim.t + 1;
        sim.run_until(confirmation);
        caller.air_channel = 1;
        if (!reverse) answer.air_channel = 1;
        CHECK(caller.ctl.offer_channel(to, {1, 2, false, true}, sim.t), "confirm on the traffic channel");
        if (!reverse) {
            CHECK(sim.run_until(sim.t + 6000, [&] { return find(answer, al::Event::CHANNEL_OFFER, confirmation); }),
                  "the moved peer can decode the confirmation");
            CHECK(answer.ctl.reply_channel(from, true, sim.t), "confirm the move over simulated air");
        }
        const auto& cfg = caller.ctl.config();
        const double confirmation_wait = cfg.twt_ms + 8 * al::TRW + cfg.twr_ms +
                                         al::TDRW + cfg.end_ms + LEVEL_BLOCK_MS + LEVEL_HANG_MS + 3 * STEP / 8.0;
        const bool complete = sim.run_until(confirmation + confirmation_wait,
                                            [&] { return find(caller, al::Event::CHANNEL_RESULT, confirmation); });
        CHECK(complete, "traffic confirmation timed out (reverse=%d, elapsed=%.1f, last TX end +%.1f, state=%s)",
              reverse, sim.t - confirmation, caller.ctl.last_tx_end() - confirmation,
              al::Controller::hs_name(caller.ctl.state()));
        const auto* verified = find(caller, al::Event::CHANNEL_RESULT, confirmation);
        CHECK(verified && verified->text == (reverse ? "no reply" : "accepted"),
              "an ACK requires both radios on the traffic channel");
        if (reverse)
            CHECK(!find(answer, al::Event::CHANNEL_OFFER, confirmation), "an unmoved peer hears no traffic-channel offer");
    }
}

static void test_aqc_cancel_queued_follow_on() {
    auto ca = config("UNITA"), cb = config("UNITB");
    ca.aqc_enabled = cb.aqc_enabled = true;
    Sim sim(ca, cb, 32, 37);
    sim.a.ctl.link("UNITB", sim.t, "", 0, true);
    if (!sim.run_until(12000, [&] { return sim.a.ctl.linked("UNITB") && sim.b.ctl.linked("UNITA"); })) {
        CHECK(false, "AQC link established");
        return;
    }
    CHECK(sim.a.ctl.offer_channel("UNITB", {1, 2, false, true}, sim.t), "queue the follow-on offer");
    sim.a.ctl.release("UNITB", sim.t);
    CHECK(sim.run_until(sim.t + 10000, [&] { return !sim.a.ctl.linked("UNITB") && !sim.b.ctl.linked("UNITA"); }),
          "release ends the current link");
    CHECK(!find(sim.b, al::Event::CHANNEL_OFFER), "a cancelled offer never reaches simulated air");
    CHECK(sim.a.tx_spans.size() == 3, "only the two handshake frames and directed release go on simulated air");
}

static void test_aqc_resource() {
    const auto voice = 1u << 0;
    const auto digital_voice = 1u << 1;
    auto ca = config("UNITA"), cb = config("UNITB");
    ca.aqc_enabled = cb.aqc_enabled = true;
    ca.aqc_resources = voice | digital_voice;
    cb.aqc_resources = voice;
    Sim fallback(ca, cb, 32, 39);
    fallback.a.ctl.link("UNITB", fallback.t, "", 0, true, 1);
    CHECK(fallback.run_until(12000, [&] { return fallback.a.ctl.linked("UNITB") && fallback.b.ctl.linked("UNITA"); }),
          "Table A-XXXIX permits clear voice when digital voice is unavailable");
    if (fallback.a.ctl.linked("UNITB") && fallback.b.ctl.linked("UNITA"))
        CHECK(fallback.a.ctl.links().at("UNITB").aqc_resource == 0 &&
              fallback.b.ctl.links().at("UNITA").aqc_resource == 0, "both peers retain the negotiated resource");

    cb.aqc_resources = 1u << 10;
    Sim unrelated(ca, cb, 32, 41);
    unrelated.a.ctl.link("UNITB", unrelated.t, "", 0, true, 1);
    unrelated.run_until(9000);
    CHECK(!unrelated.a.ctl.linked("UNITB") && !unrelated.b.ctl.linked("UNITA") &&
          unrelated.a.tx_spans.size() == 1 && unrelated.b.tx_spans.size() == 1,
          "an unrelated resource gives a refusal and no acknowledgement");
}

// After a dial change the listening before a transmission of our own wish starts again, on the new
// channel's audio (MIL-STD-188-141B A.5.4.7.1). One controller and the level detector in virtual time:
// the dial changes at T, and the new channel's audio arrives `lag` ms later.
struct DialRun {
    al::Controller ctl;
    al::Level level{4.0};
    std::mt19937 rng{1};
    std::normal_distribution<double> n{0, 300};
    double t = 0, from = -1, to = -1;  // traffic, 20 dB over the noise, on the audio's time
    std::vector<double> keyed;
    std::vector<std::pair<double, std::string>> failed;
    explicit DialRun(al::Config c = config("TSA")) : ctl(c) {}
    void run_until(double end) {
        while (t < end) {
            t += 10;
            int16_t x[STEP];
            const double g = t > from && t <= to ? 10 : 1;
            for (auto& v : x) v = int16_t(std::clamp(n(rng) * g, -32768.0, 32767.0));
            level.push(x, STEP, t);
            ctl.heard(t);
            ctl.set_busy(level.busy(t), t);
            ctl.tick(t);
            if (ctl.take_tx(t)) keyed.push_back(t);
            for (auto& e : ctl.take_events())
                if (e.kind == al::Event::FAILED) failed.push_back({t, e.text});
        }
    }
};

static void test_dial_change() {
    std::printf("listen before transmit after a dial change:\n");
    const double T = 10000, twt = al::Config{}.twt_ms, cover = al::FEED_STALL_MS;

    // Every request that listens first, quiet and busy new channel.
    for (int kind = 0; kind < 4; ++kind) {
        auto c = config("TSA");
        c.aqc_enabled = kind == 1;
        c.poll_lqa = kind == 2;
        const char* name[] = {"call", "AQC call", "poll", "group call"};
        for (double gap : {0.0, 50.0, 200.0, 500.0})
            for (double lag : {0.0, 100.0, 300.0})
                for (bool busy : {false, true}) {
                    DialRun r(c);
                    if (busy) r.from = T + lag, r.to = T + lag + 6000;
                    r.run_until(T);
                    r.ctl.dial_changed(r.t);
                    r.run_until(T + gap);
                    if (kind == 3) CHECK(r.ctl.link_many("TSB,TSC", r.t), "group call taken");
                    else r.ctl.link("TSB", r.t, "", 0, kind == 1, al::aqc::undeclared_resource, kind == 2);
                    r.run_until(T + 20000);
                    const double first = busy ? r.to + twt : T + lag + twt;
                    const double last = (busy ? r.to + 300 : T + cover) + twt + 100;
                    CHECK(!r.keyed.empty() && r.keyed.front() >= first && r.keyed.front() <= last,
                          "%s, gap %.0f, lag %.0f, busy %d: keyed at tune+%.0f, allowed %.0f to %.0f", name[kind], gap,
                          lag, busy, r.keyed.empty() ? -1 : r.keyed.front() - T, first - T, last - T);
                }
    }

    // A scan: the listening starts again at each change.
    for (double lag : {0.0, 300.0}) {
        DialRun r;
        r.run_until(T);
        r.ctl.link("TSB", r.t);  // listening already done: keyed at once
        r.run_until(T + 10);
        CHECK(r.keyed.size() == 1, "same channel, long listened: keyed at once");
        DialRun s;
        s.run_until(T);
        s.ctl.dial_changed(s.t);
        s.ctl.link("TSB", s.t);
        double last = s.t;
        for (int i = 1; i <= 8; ++i) {
            s.run_until(T + i * 700);
            s.ctl.dial_changed(last = s.t);
        }
        s.run_until(last + 10000);
        CHECK(!s.keyed.empty() && s.keyed.front() >= last + lag + twt && s.keyed.front() <= last + cover + twt + 20,
              "scan: keyed %.0f ms after the last change", s.keyed.empty() ? -1 : s.keyed.front() - last);
    }

    // A dial change during the listening.
    {
        DialRun r;
        r.run_until(500);
        r.ctl.link("TSB", r.t);
        r.run_until(1500);
        r.ctl.dial_changed(r.t);
        CHECK(r.ctl.next_deadline() && *r.ctl.next_deadline() == 1500 + cover + twt, "next deadline follows");
        r.run_until(10000);
        CHECK(!r.keyed.empty() && r.keyed.front() == 1500 + cover + twt, "during listening: keyed at %.0f",
              r.keyed.empty() ? -1 : r.keyed.front());
    }

    // The same channel again: the listening already done on it counts (A.5.4.7.1).
    {
        DialRun r;
        r.run_until(T);
        r.ctl.dial_changed(r.t);
        r.run_until(T + 5000);
        r.ctl.link("TSB", r.t);
        r.run_until(r.t + 10);
        CHECK(r.keyed.size() == 1, "5 s on the new channel: keyed at once");
    }

    // The old channel's traffic arriving late, then quiet.
    {
        DialRun r;
        r.from = 5000, r.to = T + 300;
        r.run_until(T);
        r.ctl.dial_changed(r.t);
        r.ctl.link("TSB", r.t);
        r.run_until(T + 10000);
        CHECK(!r.keyed.empty() && r.keyed.front() >= T + 300 + twt && r.keyed.front() <= T + cover + twt + 20,
              "late old traffic: keyed at tune+%.0f", r.keyed.empty() ? -1 : r.keyed.front() - T);
    }

    // A retry listens again on the new channel.
    {
        DialRun r;
        r.run_until(T);
        r.ctl.link("TSB", r.t);
        r.run_until(T + 10);
        r.run_until(T + 2000);
        r.ctl.on_tx_done(r.t);
        r.ctl.dial_changed(r.t);
        const double change = r.t;
        r.run_until(change + 20000);
        CHECK(r.keyed.size() == 2 && r.keyed.back() >= change + cover + twt, "retry at change+%.0f",
              r.keyed.size() < 2 ? -1 : r.keyed.back() - change);
    }

    // busy_max_ms: the new listening does not end a call, a busy channel does, and a dial that
    // never rests ends it too.
    auto c = config("TSA");
    c.busy_max_ms = 1500;
    for (bool busy : {false, true}) {
        DialRun r(c);
        if (busy) r.from = T, r.to = T + 20000;
        r.run_until(T);
        r.ctl.dial_changed(r.t);
        r.ctl.link("TSB", r.t);
        r.run_until(T + 10000);
        if (!busy)
            CHECK(r.keyed.size() == 1 && r.failed.empty(), "short limit, quiet new channel: keyed, not failed");
        else
            CHECK(r.keyed.empty() && r.failed.size() == 1 && r.failed[0].second == "channel busy" &&
                  r.failed[0].first == T + 1500, "busy new channel fails at the limit (%.0f)",
                  r.failed.empty() ? -1 : r.failed[0].first - T);
    }
    {
        c.busy_max_ms = 10000;
        DialRun r(c);
        r.run_until(T);
        r.ctl.dial_changed(r.t);
        r.ctl.link("TSB", r.t);
        for (int i = 1; i <= 20; ++i) {
            r.run_until(T + i * 1000);
            r.ctl.dial_changed(r.t);
        }
        CHECK(r.keyed.empty() && r.failed.size() == 1 && r.failed[0].second == "channel busy" &&
              r.failed[0].first == T + 10000 + cover + twt, "a scan without end: channel busy at %.0f",
              r.failed.empty() ? -1 : r.failed[0].first - T);
    }

    // An answer and an acknowledgment inside a handshake keep their time: the dial changes at every
    // step after the call left the caller, and each frame goes out when it does without a change.
    std::vector<std::pair<double, double>> plain_a, plain_b;
    for (bool changes : {false, true}) {
        Sim s(config("TSA"), config("TSB"), 10, 1);
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        const bool ok = s.run_until(20000, [&] {
            if (changes && !s.a.tx_spans.empty()) s.a.ctl.dial_changed(s.t), s.b.ctl.dial_changed(s.t);
            return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA");
        });
        CHECK(ok, "linked, dial changes %d", changes);
        if (!changes) plain_a = s.a.tx_spans, plain_b = s.b.tx_spans;
        else CHECK(s.a.tx_spans == plain_a && s.b.tx_spans == plain_b, "response and acknowledgment not held");
    }

    // A channel change offer on a link waits for the new channel as well.
    {
        auto ca = config("UNITA"), cb = config("UNITB");
        ca.aqc_enabled = cb.aqc_enabled = true;
        Sim s(ca, cb, 32, 37);
        s.a.ctl.link("UNITB", s.t, "", 0, true);
        CHECK(s.run_until(12000, [&] { return s.a.ctl.linked("UNITB") && s.b.ctl.linked("UNITA"); }), "AQC link");
        s.run_until(s.t + 5000);
        s.a.ctl.dial_changed(s.t), s.b.ctl.dial_changed(s.t);
        const double change = s.t;
        const size_t n = s.a.tx_spans.size();
        CHECK(s.a.ctl.offer_channel("UNITB", {1, 2, false, true}, s.t), "offer taken");
        s.run_until(change + 8000);
        CHECK(s.a.tx_spans.size() > n && s.a.tx_spans[n].first >= change + cover + twt, "offer at change+%.0f",
              s.a.tx_spans.size() > n ? s.a.tx_spans[n].first - change : -1);
    }
}

// Another transmitter of this station keys (LOCAL-TX ON to OFF): a call of our own wish listens Twt again after
// it, on audio that arrives `lag` ms late (MIL-STD-188-141B A.5.4.7). A station heard from OFF on holds the call.
static void test_own_key() {
    std::printf("listen before transmit after another transmission of the station:\n");
    const double T = 10000, off = 30000, twt = al::Config{}.twt_ms, cover = al::FEED_STALL_MS;
    for (bool during : {false, true})  // the call asked during the other key, or at its end
        for (double lag : {100.0, 500.0, 900.0})
            for (bool busy : {false, true}) {
                DialRun r;
                if (busy) r.from = off + lag, r.to = off + lag + 6000;
                r.run_until(T);
                r.level.local_tx(true, r.t);
                if (during) r.ctl.hold(r.t);  // the node's data send holds the radio
                if (during) r.ctl.link("TSB", r.t);
                r.run_until(off);
                r.ctl.own_key_over(r.t);
                r.level.local_tx(false, r.t);
                if (during) r.ctl.unhold(r.t);
                else r.ctl.link("TSB", r.t);
                r.run_until(off + 20000);
                const double first = busy ? r.to + twt : off + cover + twt;
                const double last = (busy ? r.to + 300 : off + cover) + twt + 100;
                CHECK(!r.keyed.empty() && r.keyed.front() >= first && r.keyed.front() <= last && r.failed.empty(),
                      "during %d, lag %.0f, busy %d: keyed at off+%.0f, allowed %.0f to %.0f", during, lag, busy,
                      r.keyed.empty() ? -1 : r.keyed.front() - off, first - off, last - off);
            }

    // Our own frame's key ends before its TXDONE: nothing is listened again for it.
    {
        DialRun r;
        r.run_until(T);
        r.ctl.link("TSB", r.t);
        r.run_until(T + 10);
        CHECK(r.keyed.size() == 1 && r.ctl.transmitting(), "our call is on the key");
        std::vector<std::string> lines;
        r.ctl.diagnostic = [&](const std::string& line, bool) { lines.push_back(line); };
        r.ctl.own_key_over(r.t);
        CHECK(std::find(lines.begin(), lines.end(), "station key over") == lines.end(), "own frame: no new listening");
    }

    // An answer and an acknowledgment keep their time, also with another key's end at every step.
    std::vector<std::pair<double, double>> plain_a, plain_b;
    for (bool keys : {false, true}) {
        Sim s(config("TSA"), config("TSB"), 10, 1);
        s.run_until(3000);
        s.a.ctl.link("TSB", s.t);
        const bool ok = s.run_until(20000, [&] {
            if (keys && !s.a.tx_spans.empty()) s.a.ctl.own_key_over(s.t), s.b.ctl.own_key_over(s.t);
            return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA");
        });
        CHECK(ok, "linked, other keys %d", keys);
        if (!keys) plain_a = s.a.tx_spans, plain_b = s.b.tx_spans;
        else CHECK(s.a.tx_spans == plain_a && s.b.tx_spans == plain_b, "response and acknowledgment not held");
    }
}

// A receive input that delivers nothing, or digital zeros, is not a quiet channel: no call of our own wish goes
// out (MIL-STD-188-141B A.5.4.7). The driver reports sound with sound(); here from T on, every `step` ms.
static void test_no_receive_sound() {
    std::printf("no receive sound:\n");
    const double T = 10000, twt = al::Config{}.twt_ms, stall = al::FEED_STALL_MS;
    const std::string why = "no receive sound: the station cannot listen before it calls";
    {
        auto c = config("TSA");
        c.busy_max_ms = 8000;
        DialRun r(c);
        r.ctl.expect_sound();
        r.run_until(T);
        r.ctl.link("TSB", r.t);
        r.run_until(T + 30000);
        CHECK(r.keyed.empty() && r.failed.size() == 1 && r.failed[0].second == why &&
              r.failed[0].first <= T + c.busy_max_ms + stall + twt + 20,
              "never any sound: not keyed, failed with the reason at %.0f: %s",
              r.failed.empty() ? -1 : r.failed[0].first - T, r.failed.empty() ? "-" : r.failed[0].second.c_str());
    }
    for (double step : {10.0, 900.0, 5000.0}) {  // sound every `step` ms; 5000: gaps longer than FEED_STALL_MS
        DialRun r;
        r.ctl.expect_sound();
        for (double t = 10; t <= T; t += step) r.run_until(t), r.ctl.sound(r.t);
        r.ctl.link("TSB", r.t);
        const double asked = r.t;
        for (double t = asked + 10; t < asked + 4000; t += step) r.run_until(t), r.ctl.sound(r.t);
        if (step < stall)
            CHECK(!r.keyed.empty() && r.keyed.front() <= asked + 20, "gaps of %.0f ms hold nothing", step);
        else
            CHECK(r.keyed.empty(), "gaps of %.0f ms: not keyed", step);
    }
    {
        DialRun r;  // the sound comes back: Twt from then
        r.ctl.expect_sound();
        r.run_until(T);
        r.ctl.link("TSB", r.t);
        r.run_until(T + 5000);
        CHECK(r.keyed.empty(), "no sound: not keyed");
        const double back = r.t;
        while (r.t < back + 6000) r.ctl.sound(r.t), r.run_until(r.t + 10);
        CHECK(!r.keyed.empty() && r.keyed.front() >= back + twt - 20 && r.keyed.front() <= back + twt + 40,
              "keyed %.0f ms after the sound came back", r.keyed.empty() ? -1 : r.keyed.front() - back);
    }
    // The called station reads no sound at all: its answer goes out at its time.
    Sim s(config("TSA"), config("TSB"), 10, 1);
    s.b.ctl.expect_sound();
    s.run_until(3000);
    s.a.ctl.link("TSB", s.t);
    CHECK(s.run_until(20000, [&] { return s.a.ctl.linked("TSB") && s.b.ctl.linked("TSA"); }), "answer not held");
}

static void test_lqa_poll() {
    auto ca = config("TSA"), cb = config("TSB");
    ca.poll_lqa = cb.poll_lqa = true;
    for (bool reverse : {false, true}) {
        Sim s(ca, cb, 20, 51);
        auto& caller = reverse ? s.b : s.a;
        auto& answer = reverse ? s.a : s.b;
        const auto from = caller.ctl.config().self;
        const auto to = answer.ctl.config().self;
        caller.ctl.link(to, s.t, "", 0, false, al::aqc::undeclared_resource, true);
        CHECK(s.run_until(18000, [&] { return find(caller, al::Event::POLLED) && find(answer, al::Event::POLLED); }),
              "both peers report the poll");
        for (const auto* station : {&caller, &answer}) {
            const auto* report = find(*station, al::Event::POLLED);
            CHECK(report && report->rx.valid() && report->tx.valid(), "both directions were measured");
            CHECK(station->ctl.links().empty() && !find(*station, al::Event::LINKED),
                  "a poll ends on the third leg without exposing a traffic link");
        }
        CHECK(caller.tx_spans.size() == 2 && answer.tx_spans.size() == 1, "the individual poll uses three frames");
    }

    cb.poll_lqa = false;
    Sim unchanged(ca, cb, 20, 52);
    unchanged.a.ctl.link("TSB", unchanged.t, "", 0, false, al::aqc::undeclared_resource, true);
    CHECK(unchanged.run_until(18000, [&] { return find(unchanged.a, al::Event::FAILED); }),
          "a responder without a poll report request gives no successful poll");
    CHECK(!find(unchanged.a, al::Event::POLLED) && unchanged.a.ctl.links().empty() &&
          unchanged.b.ctl.links().empty(), "an incomplete poll cannot establish a link");
}

// Inject decoded words at their on-air ends (Table A-XV), through the
// same on_word, tick, take_tx and on_tx_done paths as the audio simulator.
using Words = std::vector<uint32_t>;
using P = al::PreambleType;

static void deliver(al::Controller& c, const Words& w, double start, unsigned votes = 48) {
    for (auto raw : w) {
        start += al::TRW;
        c.on_word({P(raw >> 21), raw & 0x1fffff, true, false, votes, 0, 20, start}, start);
    }
    c.tick(start + al::TLWW + c.config().end_ms);
}

static Words transmit(al::Controller& c, double t) {
    c.tick(t);
    auto w = c.take_tx(t);
    CHECK(w, "expected a frame at %.2f ms", t);
    if (!w) return {};
    c.on_tx_done(t + w->size()*al::TRW);
    return *w;
}

static void test_star_group() {
    // A.5.5.4.3.1-.2 and Annex B Tsc: distinct rotating prefixes,
    // complete address list twice, REP only for adjacent TOs.
    auto cfg = config("XXX");
    cfg.lqa = false;
    al::Controller caller(cfg);
    CHECK(!caller.link_many("AAA,BBB,CCC,DDD,EEE,FFF", 0), "five prefixes maximum");
    CHECK(!caller.link_many("AAAAAAAAAAAAAAA,BBBBBBBBBBBBBBB,CCCCCCCCC", 0), "12 words maximum");
    CHECK(caller.link_many("AAA,BBBBB,CCCCCC", 0, 4*al::TRW), "star group accepted");
    // A.5.4.7.1: no key while busy or before Twt.
    caller.set_busy(true, 2000);
    caller.tick(2100);
    CHECK(!caller.take_tx(2100), "busy");
    caller.set_busy(false, 2100);
    caller.tick(4099);
    CHECK(!caller.take_tx(4099), "quiet interval incomplete");
    auto call = transmit(caller, 4100);
    const double end = 4100 + call.size()*al::TRW;
    if (call.size() < 15) { CHECK(false, "short group call"); return; }
    CHECK(P(call[0]>>21) == P::THRU && P(call[1]>>21) == P::REP &&
          P(call[2]>>21) == P::THRU && P(call[3]>>21) == P::REP, "scan rotation");
    const auto lead = call.end()-11;
    CHECK(P(lead[0]>>21) == P::TO && P(lead[1]>>21) == P::REP && P(lead[2]>>21) == P::DATA &&
          P(lead[3]>>21) == P::TO && std::equal(lead, lead+5, lead+5), "leading call twice");
    // A.5.5.4.3.4: stop after a repeated miss, stay for a match.
    al::Controller miss(config("DDD")), match(config("BBB"));
    for (size_t i = 0; i < 4; ++i) {
        al::RxWord word{P(call[i]>>21), call[i]&0x1fffff, true};
        word.t_end = (i+1)*al::TRW;
        for (auto* r : {&miss,&match}) r->on_word(word, word.t_end);
        CHECK(match.scan_paused() && miss.scan_paused() == (i<3), "scan decision");
    }
    CHECK(call.size()==17, "Annex B Tsc rounds up to whole rotations");
    // A.5.5.4.3.4-.7 worked example. Reverse slots and unequal lengths.
    al::Controller a(config("AAA")), b(config("BBBBB")), c(config("CCCCCC"));
    for (auto* r : {&a,&b,&c}) deliver(*r, call, 4100);
    for (auto [r, ticks] : std::vector<std::pair<al::Controller*,int>>{{&c,14},{&b,31},{&a,48}}) {
        double t = end + ticks*al::TW;
        CHECK(r->response_epoch() == end && r->response_order() ==
              "group/" + std::to_string(r == &c ? 1 : r == &b ? 2 : 3) + "/0/AAA,BBBBB,CCCCCC",
              "standing answer order preserves reverse slot and decoded list");
        CHECK(!r->take_tx(t-0.1), "no early reply");
        auto reply = transmit(*r, t);
        if (r != &b) deliver(caller, reply, t);  // one response lost
    }
    double t = end + 62*al::TW;
    caller.tick(t-0.1);
    CHECK(!caller.take_tx(t-0.1), "wait through Twrn");
    auto ack = transmit(caller, t);
    for (auto* r : {&a,&b,&c}) deliver(*r, ack, t);
    CHECK(a.linked("XXX") && c.linked("XXX") && !b.linked("XXX") &&
          b.state() == al::Controller::Hs::NONE, "only acknowledged members link");
    // A.5.5.4.3.4: late entry in the second list, Twan max (Annex B).
    al::Controller late(config("BBBBB"));
    deliver(late, Words(call.end()-5,call.end()), end-5*al::TRW);
    CHECK(!late.take_tx(end+31*al::TW-1), "late entry keeps slot");
    transmit(late,end+31*al::TW);
    late.tick(end+187*al::TW);
    CHECK(late.state()==al::Controller::Hs::WAIT_ACK, "wait through Twan max");
    // Twan bounds the acknowledgment's start; its first word ends a Trw later.
    late.tick(end+188*al::TW+al::TRW+late.config().end_ms+1);
    CHECK(!late.scan_paused(), "resume scanning at Twan max");
    CHECK(caller.linked("AAA") && caller.linked("CCCCCC") && caller.links().size()==2, "caller links");
}

// The words of a frame that goes on the air at `air`, each given at its end, with the station's
// clock running from `from` as the driver runs it.
static void hear(al::Controller& c, const Words& w, double from, double air) {
    size_t i = 0;
    for (double t = from; t < air + (w.size() + 3)*al::TRW; t += 10) {
        for (; i < w.size() && air + (i + 1)*al::TRW <= t; ++i) {
            const double end = air + (i + 1)*al::TRW;
            c.on_word({P(w[i] >> 21), w[i] & 0x1fffff, true, false, 48, 0, 20, end}, end);
        }
        c.tick(t);
    }
}

// A.5.5.4.1: a group call with the key delays of stations with radio heads, the caller named in
// its own group (its slot stays empty). The called stations take an acknowledgment that starts
// within Twan = Twrn + 2 Trw, and give up when none does.
static void test_group_ack_timing() {
    constexpr double CALL_KEY = 593, REPLY_KEY = 379;  // ms from the order to the audio
    struct Case { const char* caller; std::vector<std::string> called; };
    for (const Case& k : {Case{"CCCCCC", {"GGGGGG"}}, Case{"CCC", {"GGG"}},
                          Case{"CCCCCC", {"GGGGGG", "HHHHHH"}}, Case{"CCC", {"GGG", "HHH", "JJJ"}}}) {
        // ack_late: ms from Twrn to the acknowledgment's audio; below 0: no acknowledgment.
        for (double ack_late : {0.0, CALL_KEY, al::TDRW - 1, al::TDRW + 20, -1.0}) {
            std::string target = k.caller;
            al::Members list{k.caller};
            for (auto& m : k.called) { target += "," + m; list.push_back(m); }
            al::Controller caller(config(k.caller));
            CHECK(caller.link_many(target, 0), "group %s", target.c_str());
            caller.tick(4000);
            auto call = caller.take_tx(4000);
            if (!call) { CHECK(false, "group call"); return; }
            const double air = 4000 + CALL_KEY, end = air + call->size()*al::TRW;
            caller.on_tx_done(end);
            const auto edges = al::slot_edges(al::CallKind::group, list, k.caller, true);
            const double twrn = end + edges.back(), twan = twrn + al::TDRW;
            std::vector<std::unique_ptr<al::Controller>> called;
            std::vector<double> sent;
            for (size_t n = 0; n < k.called.size(); ++n) {
                called.push_back(std::make_unique<al::Controller>(config(k.called[n])));
                auto& r = *called.back();
                deliver(r, *call, air);
                // Reverse order of the list: the last named answers in slot 1.
                const double due = end + edges[k.called.size() - n];
                r.tick(due);
                auto reply = r.take_tx(due);
                if (!reply) { CHECK(false, "slotted response %s", k.called[n].c_str()); return; }
                sent.push_back(due + REPLY_KEY + reply->size()*al::TRW);
                r.on_tx_done(sent.back());
                hear(caller, *reply, due, due + REPLY_KEY);
            }
            caller.tick(twrn - 1);
            CHECK(!caller.take_tx(twrn - 1), "the caller waits through Twrn");
            caller.tick(twrn);
            auto ack = caller.take_tx(twrn);
            if (!ack) { CHECK(false, "acknowledgment %s", target.c_str()); return; }
            for (size_t n = 0; n < called.size(); ++n) {
                auto& r = *called[n];
                const bool in_time = ack_late >= 0 && ack_late <= al::TDRW;
                if (ack_late >= 0) hear(r, *ack, sent[n], twrn + ack_late);
                else {
                    r.tick(twan);
                    CHECK(r.state() == al::Controller::Hs::WAIT_ACK, "an acknowledgment may still start at Twan");
                    r.tick(twan + al::TRW + r.config().end_ms);
                    CHECK(r.state() == al::Controller::Hs::NONE, "gives up after Twan");
                }
                CHECK(r.linked(k.caller) == in_time, "%s, %s, acknowledgment %.0f ms after Twrn: linked %d",
                      target.c_str(), k.called[n].c_str(), ack_late, int(r.linked(k.caller)));
            }
        }
    }
}

static void test_allcall() {
    // A.5.2.4.7 and A.5.5.4.4: global and last-character matches,
    // TIS listens until Twa, TWAS resumes scan, neither ever keys.
    for (auto target : {"@?@", "@A@", "@B@", "@B@,@A@"}) {
        for (bool twas : {false,true}) {
            al::Controller caller(config("XXX")), r(config("AAA"));
            CHECK(caller.link_many(target, 0, 2*al::TRW, "", twas), "valid selector");
            auto w = transmit(caller, 2000);
            deliver(r, w, 2000);
            CHECK(r.linked("XXX") == (!twas && std::string(target)!="@B@"), "AllCall %s", target);
            CHECK(!r.take_tx(12000) && caller.state()==al::Controller::Hs::NONE, "no reply or wait");
            r.tick(50000);
            CHECK(!r.linked("XXX") && !r.take_tx(50000), "silent expiry");
        }
    }
    al::Controller caller(config("XXX"));
    // A.5.5.4.4: quick ID without CMD, and operator inhibit.
    auto bad = al::calling_cycle({"@?@"});
    bad.push_back(al::word24(P::FROM, al::chars21("XXX")));
    bad.push_back(al::word24(P::TIS, al::chars21("XXX")));
    al::Controller r(config("AAA"));
    deliver(r,bad,0);
    CHECK(!r.scan_paused(), "no command after quick ID");
    auto cfg = config("AAA");
    cfg.accept_all = false;
    al::Controller disabled(cfg);
    bad.erase(bad.begin()+2);
    deliver(disabled,bad,0);
    CHECK(!disabled.scan_paused(), "AllCall inhibited");
    CHECK(!caller.link_many("@?@,@B@",0) && !caller.link_many("@B@,AAA",0), "exclusive selectors");
}

static void test_anycall() {
    // A.5.2.4.8 and A.5.5.4.5: selector, responder address budget,
    // tuning slot zero, PRN slots 1..16, LQA adds 3 Tw.
    for (bool lqa : {false,true}) {
        auto cfg = config("XXX");
        cfg.lqa = lqa;
        al::Controller caller(cfg);
        CHECK(caller.link_many("@@?", 0), "AnyCall");
        auto w = transmit(caller, 2000);
        const double end = 2000 + w.size()*al::TRW;
        const double width = (lqa ? 23 : 20)*al::TW;
        al::Controller r(config("AAA"));
        deliver(r, w, 2000);
        const auto due = r.next_deadline();
        if (!due) { CHECK(false, "PRN response expected"); return; }
        const int slot = int(std::lround((*due-end)/width));
        CHECK(slot>=1 && slot<=16 && std::abs(*due-end-slot*width)<0.001, "random slot");
        auto reply = transmit(r, *due);
        CHECK(reply.size()==size_t(3+lqa), "response width");
        // Two decoded candidates in one slot, a second distinct slot,
        // and a lost collision. The best candidate wins, one ACK after all slots.
        if (reply.empty()) return;
        Words other = reply;
        other.back() = al::word24(P::TIS, al::chars21("BBB"));
        deliver(caller, other, *due, 40);
        deliver(caller, reply, *due);
        other.back() = al::word24(P::TIS, al::chars21("CCC"));
        deliver(caller, other, end + (slot==16 ? 15 : 16)*width);
        double t = end+17*width;
        caller.tick(t-1);
        CHECK(!caller.take_tx(t-1), "wait for all 16 slots");
        auto ack = transmit(caller,t);
        deliver(r,ack,t);
        CHECK(r.linked("XXX") && caller.linked("AAA") && caller.linked("CCC") &&
              !caller.linked("BBB"), "best decode and multiple responders");
    }
    // A.5.5.4.5: a TWAS ACK returns everyone to scan. An undecodable
    // collision yields no addresses to acknowledge.
    for (bool lost : {false, true}) {
        al::Controller caller(config("XXX")), r(config("AAA"));
        CHECK(caller.link_many("@@?", 0, 0, "", true), "return to scan requested");
        auto w = transmit(caller, 2000);
        deliver(r,w,2000);
        const double t = 2000 + w.size()*al::TRW + 17*23*al::TW;
        auto due = r.next_deadline();
        if (!due) { CHECK(false, "expected response"); return; }
        auto reply = transmit(r,*due);
        if (lost) {
            caller.tick(t);
            CHECK(!caller.take_tx(t), "nothing decoded, no ACK");
            r.tick(t+al::TDRW+al::TRW+r.config().end_ms+1);
        } else {
            deliver(caller, reply, *due);
            auto ack = transmit(caller,t);
            CHECK(!ack.empty() && P(ack.back()>>21)==P::TWAS, "return to scan");
            deliver(r,ack,t);
        }
        CHECK(!caller.scan_paused() && !r.scan_paused(), "both resume scan");
    }
    for (auto target : {"@@A","@AA","@BA","@@B","@@B,@@A"}) {
        al::Controller caller(config("XXX")), r(config("AAA")), long_addr(config("AAAAAAAAAA"));
        CHECK(caller.link_many(target, 0), "selective AnyCall");
        auto w = transmit(caller, 2000);
        deliver(r,w,2000);
        deliver(long_addr,w,2000);
        CHECK(r.slotted_reply() == (std::string(target)!="@BA" && std::string(target)!="@@B"),
              "suffix %s", target);
        CHECK(!long_addr.slotted_reply(), "five-word budget");
    }
}

// A.5.5.4.3-.5: exercise the complete modulator and receiver, including
// acquisition during Tsc. One group member is silent.
static void test_collective_audio() {
    for (std::string target : {"AAA,BBB", "@?@", "@@?"}) {
        Sim sim(config("XXX"), config("AAA"), 24, 61);
        sim.a.ctl.link(target, 0, "", 4*al::TRW);
        const bool all = target == "@?@";
        CHECK(sim.run_until(70000, [&] {
            return sim.b.ctl.linked("XXX") && (all || sim.a.ctl.linked("AAA"));
        }), "audio link %s", target.c_str());
        CHECK(sim.b.tx_spans.size() == (all ? 0u : 1u), "response count %s", target.c_str());
    }
}

int main(int argc, char** argv) {

    if (argc > 1 && !std::strcmp(argv[1], "--aqc")) {
        test_aqc_handshake();
        test_aqc_resource();
        test_aqc_follow_on();
        test_aqc_cancel_queued_follow_on();
        return failures ? 1 : 0;
    }
    if (argc > 1 && !std::strcmp(argv[1], "--visit")) {
        test_visit();
        return failures != 0;
    }
    if (argc > 1 && !std::strcmp(argv[1], "--lqa-poll")) {
        test_lqa_poll();
        return failures != 0;
    }
    test_star_group();
    test_group_ack_timing();
    test_allcall();
    test_anycall();
    test_collective_audio();
    if (argc > 1 && !std::strcmp(argv[1], "--collective")) return failures != 0;
    const bool quick = argc > 1 && !std::strcmp(argv[1], "--quick");
    test_handshake();
    test_absent();
    test_twa();
    test_appa_twa();
    test_data_twa();
    test_hold();
    test_amd();
    test_extended();
    test_busy();
    test_release_listening();
    test_release_handed_out();
    test_frame_arriving();
    test_dial_change();
    test_own_key();
    test_no_receive_sound();
    test_visit();
    test_floor_after_key();
    test_crossed();
    test_not_keyed();
    test_scanning_call();
    test_reply_during_feed_stall();
    sweep(quick);
    test_reply_played(quick);
    if (failures) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}
