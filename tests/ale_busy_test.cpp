// SPDX-License-Identifier: GPL-3.0-or-later
//
// Listen before transmit (MIL-STD-188-141B A.5.4.7) with made signals, no recording: the channel detector
// (Level) and the operator's override, in virtual time. Also builds against the detector of before (occupied()
// and link_override() are then busy() and link()), where the checks it was written for fail.
//
//   ale_busy_test            all checks
//   ale_busy_test --table    only the probability and false alarm figures, printed

#include "ale_link.h"

#include <algorithm>
#include <cstdio>
#include <memory>
#include <cstring>
#include <random>
#include <string>
#include <vector>

namespace al = gale::alelink;

static int failures = 0;
#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (!(cond)) {                                                     \
            ++failures;                                                    \
            std::printf("  FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
            std::printf(__VA_ARGS__);                                      \
            std::printf("\n");                                             \
        }                                                                  \
    } while (0)

namespace {

constexpr double FS = 8000, NOISE = 300;  // noise RMS, white: 4 kHz; SNR figures are in 3 kHz
const double PI = std::acos(-1.0);

// The detector's decision, and the older one's.
template <class L>
auto occupied(const L& l, double t, int) -> decltype(l.occupied(t)) { return l.occupied(t); }
template <class L>
bool occupied(const L& l, double t, long) { return l.busy(t); }
template <class C>
auto order(C& c, const std::string& p, double t, int) -> decltype(c.link_override(p, t), void()) { c.link_override(p, t); }
template <class C>
void order(C& c, const std::string& p, double t, long) { c.link(p, t); }
template <class C>
auto withdraw(C& c, int) -> decltype(c.withdraw_override(), void()) { c.withdraw_override(); }
template <class C>
void withdraw(C&, long) {}

// The controller told what the detector reads, as src/ale_link.cpp does.
template <class C, class L>
auto tell(C& c, const L& l, double t, int) -> decltype(l.settling(t), void()) {
    c.set_busy(l.occupied(t), t, l.busy(t), !l.settling(t));
}
template <class C, class L>
void tell(C& c, const L& l, double t, long) { c.set_busy(l.busy(t), t); }
template <class L>
auto retune(L& l, const std::string& key, double t, int) -> decltype(l.retune(key, t, 0.0), void()) {
    l.retune(key, t, al::FEED_STALL_MS);
}
template <class L>
void retune(L&, const std::string&, double, long) {}

// STATUS's channel words with the controller's own count of the silence, and a block owed to a hold.
template <class L, class C>
auto status(const L& l, const C& c, double t, bool owed, int) -> decltype(l.report(t, false, false, c.listen_from(), owed)) {
    return l.report(t, false, false, c.listen_from(), owed);
}
template <class L, class C>
std::string status(const L& l, const C&, double t, bool, long) { return l.busy(t) ? "chan=busy" : "chan=clear"; }

// STATUS's channel words (none on the detector of before).
template <class L>
auto words(const L& l, double t, bool tx, bool rx, int) -> decltype(l.report(t, tx, rx)) { return l.report(t, tx, rx); }
template <class L>
std::string words(const L&, double, bool, bool, long) { return ""; }

enum class Kind { none, carrier, fsk, ale, psk110, psk1200, voice };
const char* name(Kind k) {
    static const char* n[] = {"noise", "carrier", "FSK", "ALE", "2400 Bd PSK", "1200 Bd PSK", "voice-like"};
    return n[int(k)];
}

// A made signal of unit power (voice: over its sounding parts), one sample at a time.
struct Source {
    Kind kind;
    std::mt19937 rng;
    std::uniform_real_distribution<double> u{0, 1};
    std::normal_distribution<double> g{0, 1};
    size_t n = 0, left = 0;
    double phase = 0, f = 1500, f0 = 140, formant1 = 500, formant2 = 1500, amp = 1;
    bool silent = false, unvoiced = false;
    std::vector<double> pulse;
    std::vector<std::pair<double, double>> symbols;  // I, Q of the last symbols in the pulse
    double sym_at = 0;

    Source(Kind k, unsigned seed) : kind(k), rng(seed), symbols(12, {0, 0}) {}

    // A root-raised-cosine pulse at symbol time x (in symbols), roll-off b.
    static double rrc(double x, double b) {
        if (std::fabs(x) < 1e-9) return 1 - b + 4 * b / PI;
        if (std::fabs(std::fabs(x) - 1 / (4 * b)) < 1e-9)
            return b / std::sqrt(2.0) * ((1 + 2 / PI) * std::sin(PI / (4 * b)) + (1 - 2 / PI) * std::cos(PI / (4 * b)));
        return (std::sin(PI * x * (1 - b)) + 4 * b * x * std::cos(PI * x * (1 + b))) /
               (PI * x * (1 - 16 * b * b * x * x));
    }

    // 8-PSK at `baud` on 1800 Hz.
    double psk(double baud) {
        sym_at += baud / FS;
        while (sym_at >= 1) {
            sym_at -= 1;
            symbols.erase(symbols.begin());
            const double a = std::floor(u(rng) * 8) * PI / 4;
            symbols.push_back({std::cos(a), std::sin(a)});
        }
        double i = 0, q = 0;
        for (size_t k = 0; k < symbols.size(); ++k) {
            const double p = rrc(double(symbols.size() / 2) - double(k) - 1 + sym_at, 0.25);
            i += symbols[k].first * p;
            q += symbols[k].second * p;
        }
        const double w = 2 * PI * 1800 * double(n) / FS;
        return std::sqrt(2.0) * (i * std::cos(w) - q * std::sin(w)) / 1.0;
    }

    double next() {
        ++n;
        double v = 0;
        switch (kind) {
            case Kind::none: return 0;
            case Kind::carrier: return std::sqrt(2.0) * std::sin(2 * PI * 1500 * double(n) / FS);
            case Kind::fsk:
                if (left == 0) {
                    left = size_t(FS / 75);
                    f = u(rng) < 0.5 ? 1575 : 2425;
                }
                break;
            case Kind::ale:
                if (left == 0) {
                    left = 64;
                    f = 750 + 250 * std::floor(u(rng) * 8);
                }
                break;
            case Kind::psk110: return psk(2400);
            case Kind::psk1200: return psk(1200);
            case Kind::voice:
                // Syllables of voiced harmonics and unvoiced noise, word gaps and sentence pauses.
                if (left == 0) {
                    silent = !silent && u(rng) < 0.25;
                    left = size_t(FS * (silent ? 0.1 + 0.4 * u(rng) : 0.12 + 0.18 * u(rng)));
                    unvoiced = u(rng) < 0.2;
                    f0 = 100 + 80 * u(rng);
                    formant1 = 300 + 500 * u(rng);
                    formant2 = 900 + 1300 * u(rng);
                    amp = std::pow(10.0, (-6 + 9 * u(rng)) / 20);
                }
                --left;
                if (silent) return 0;
                if (unvoiced) return amp * 0.7 * g(rng);
                phase += 2 * PI * f0 / FS;
                for (int k = 2; k * f0 < 3000; ++k) {
                    const double h = std::exp(-std::pow((k * f0 - formant1) / 200, 2)) +
                                     0.6 * std::exp(-std::pow((k * f0 - formant2) / 300, 2)) + 0.05;
                    v += h * std::sin(k * phase + k * k);
                }
                return amp * v * 1.1;
        }
        --left;
        phase += 2 * PI * f / FS;
        return std::sqrt(2.0) * std::sin(phase);
    }
};

// One detector fed with noise of NOISE*noise_gain and a signal at `snr` dB in 3 kHz.
struct Air {
    al::Level level{4.0};
    std::mt19937 rng;
    std::normal_distribution<double> g{0, NOISE};
    double t = 0;
    size_t total = 0, busy_steps = 0;
    explicit Air(unsigned seed) : rng(seed) {}
    // `each` is called after every 10 ms.
    template <class F>
    void run(double ms, Source* s, double snr, double noise_gain, F each) {
        const double a = s ? NOISE * std::sqrt(3000.0 / 4000.0) * std::pow(10.0, snr / 20) : 0;
        for (double end = t + ms; t < end - 1e-9;) {
            int16_t x[80];
            for (auto& v : x)
                v = int16_t(std::clamp(g(rng) * noise_gain + (s ? a * s->next() : 0), -32768.0, 32767.0));
            t += 10;
            level.push(x, 80, t);
            each();
        }
    }
    // The longest the channel reads not occupied at a stretch: a call goes after Twt of that.
    double longest_free(double ms, Source* s, double snr) {
        double run_ms = 0, longest = 0;
        run(ms, s, snr, 1, [&] {
            run_ms = occupied(level, t, 0) ? 0 : run_ms + 10;
            longest = std::max(longest, run_ms);
        });
        return longest;
    }
    // The share of the time the channel reads busy.
    double busy_share(double ms, Source* s, double snr, double noise_gain = 1) {
        size_t n = 0, b = 0;
        run(ms, s, snr, noise_gain, [&] {
            ++n;
            b += occupied(level, t, 0);
        });
        return n ? double(b) / double(n) : 0;
    }
};

// Table A-I: the share of 2 s dwells that read busy.
double detection(Kind k, double snr, int dwells) {
    Air air(unsigned(100 + int(k) * 10 + int(snr)));
    Source s(k, 7);
    int hit = 0;
    for (int i = 0; i < dwells; ++i) {
        air.run(6000, nullptr, 0, 1, [] {});
        bool seen = false;
        air.run(2000, &s, snr, 1, [&] { seen = seen || occupied(air.level, air.t, 0); });
        hit += seen;
    }
    return double(hit) / dwells;
}

void table(bool check) {
    std::printf("table A-I (2 s dwell, AWGN, SNR in 3 kHz):\n");
    const struct {
        Kind k;
        double snr, need;
    } rows[] = {{Kind::ale, 0, .80},    {Kind::ale, 6, .99},     {Kind::voice, 6, .80},   {Kind::voice, 9, .99},
                {Kind::psk110, 0, .80}, {Kind::psk110, 6, .99},  {Kind::psk1200, 0, .80}, {Kind::psk1200, 6, .99}};
    for (const auto& r : rows) {
        const double p = detection(r.k, r.snr, 200);
        std::printf("  %-12s %2.0f dB: %.3f (required %.2f)\n", name(r.k), r.snr, p, r.need);
        if (check) CHECK(p >= r.need, "%s at %.0f dB: %.3f", name(r.k), r.snr, p);
    }
    // Where 0.80 is reached (PSK at 0 dB misses it).
    for (Kind k : {Kind::psk110, Kind::psk1200})
        for (double snr : {1.0, 2.0, 3.0})
            std::printf("  curve %-12s %2.0f dB: %.3f\n", name(k), snr, detection(k, snr, 200));
    Air air(3);
    air.run(3000, nullptr, 0, 1, [] {});
    const double fa = air.busy_share(1800000, nullptr, 0);
    std::printf("  false alarm, noise alone, 30 min: %.4f of the time (at most 0.01)\n", fa);
    if (check) CHECK(fa <= 0.01, "false busy %.4f", fa);
}

const Kind SIGNALS[] = {Kind::carrier, Kind::fsk, Kind::ale, Kind::psk110, Kind::psk1200, Kind::voice};

void steady() {
    std::printf("a steady signal stays busy:\n");
    for (Kind k : SIGNALS)
        for (double snr : {3.0, 10.0, 20.0}) {
            Air air(11);
            Source s(k, 5);
            air.run(30000, nullptr, 0, 1, [] {});
            air.run(3000, &s, snr, 1, [] {});
            // Voice has real pauses: what counts is that none is long enough for a call (Twt, 2 s).
            if (k == Kind::voice) {
                const double free = air.longest_free(200000, &s, snr);
                CHECK(free < 2000, "%s at %.0f dB: free for %.0f ms at a stretch", name(k), snr, free);
                continue;
            }
            const double share = air.busy_share(200000, &s, snr);
            CHECK(share > 0.99, "%s at %.0f dB reads busy %.3f of 200 s", name(k), snr, share);
        }
}

void at_the_start() {
    std::printf("a signal there at the start, or directly after a retune:\n");
    for (Kind k : SIGNALS)
        for (double snr : {6.0, 20.0}) {
            Air air(12);
            Source s(k, 5);
            air.run(1500, &s, snr, 1, [] {});
            if (k == Kind::voice) {
                const double free = air.longest_free(60000, &s, snr);
                CHECK(free < 2000, "%s at %.0f dB, there at the start: free %.0f ms", name(k), snr, free);
                continue;
            }
            const double share = air.busy_share(60000, &s, snr);
            CHECK(share > 0.99, "%s at %.0f dB, there at the start: busy %.3f", name(k), snr, share);
        }
}

void noise_and_end() {
    std::printf("a true rise of the noise is learned, and a signal that ends leaves the channel clear:\n");
    for (double step : {3.0, 10.0, 20.0}) {
        Air air(13);
        air.run(30000, nullptr, 0, 1, [] {});
        const double gain = std::pow(10.0, step / 20);
        air.run(2 * step * 1000 + 3000, nullptr, 0, gain, [] {});
        const double share = air.busy_share(60000, nullptr, 0, gain);
        CHECK(share < 0.01, "noise %.0f dB up: busy %.3f after the floor has had time", step, share);
    }
    for (Kind k : SIGNALS) {
        Air air(14);
        Source s(k, 5);
        air.run(10000, nullptr, 0, 1, [] {});
        air.run(60000, &s, 10, 1, [] {});
        air.run(1500, nullptr, 0, 1, [] {});
        const double share = air.busy_share(10000, nullptr, 0);
        CHECK(share < 0.01, "after %s ends: busy %.3f from 1.5 s on", name(k), share);
        CHECK(!air.level.busy(air.t), "the level clears");
    }
}

void unknown_is_not_clear() {
    std::printf("a channel not heard is not clear:\n");
    al::Level level{4.0};
    CHECK(!occupied(level, 0, 0), "before any audio the decision is the controller's (no receive sound)");
    Air air(15);
    air.run(300, nullptr, 0, 1, [] {});
    CHECK(occupied(air.level, air.t, 0), "before the floor is learned");
    air.run(5000, nullptr, 0, 1, [] {});
    CHECK(!occupied(air.level, air.t, 0), "clear after 5 s of noise");
    CHECK(!occupied(air.level, air.t + 2000, 0), "the feed has stopped: the controller's rule holds the call");
}

// STATUS's channel word: clear only when the receiver knows.
void channel_words() {
    std::printf("the channel's words:\n");
    Air air(16);
    al::Level& level = air.level;
    const auto is = [&](const std::string& want, bool tx = false, bool rx = false) {
        const std::string got = words(level, air.t, tx, rx, 0);
        const bool exact = want.rfind("chan=unknown", 0) == 0;
        CHECK(exact ? got == want : got.substr(0, got.find(' ')) == want, "want %s at %.0f ms, got \"%s\"",
              want.c_str(), air.t, got.c_str());
        return got;
    };
    const auto feed = [&](double ms, double gain) { air.run(ms, nullptr, 0, gain, [] {}); };
    const auto over = [](const std::string& line) {
        const auto at = line.find(" over=");
        return at == std::string::npos ? -999.0 : std::atof(line.c_str() + at + 6);
    };
    is("chan=unknown why=no-audio");  // nothing heard
    CHECK(words(level, 0, false, true, 0) == "chan=busy", "a frame arriving is busy without a level");
    feed(100, 1);
    is("chan=unknown why=no-floor");  // the first block only seeds the floor
    feed(700, 1);
    is("chan=unknown why=no-floor");  // under 1 s of blocks
    CHECK(words(level, air.t, false, true, 0) == "chan=busy", "a frame arriving with no floor: busy, no level");
    feed(800, 1);
    CHECK(std::fabs(over(is("chan=clear"))) < 4, "quiet");
    CHECK(over(is("chan=busy", false, true)) != -999.0, "a frame under the threshold is busy, with its level");
    feed(200, 10);
    CHECK(over(is("chan=busy")) > 4 && level.busy(air.t), "loud, with its level");
    // The feed stops, straight after a loud block, and again after a quiet one: never clear from 300 ms on.
    for (double gap = 0; gap < 2000; gap += 10, air.t += 10)
        CHECK(words(level, air.t, false, false, 0).rfind("chan=clear", 0) != 0, "clear %.0f ms into a stall", gap);
    is("chan=unknown why=no-audio");
    feed(200, 1);
    is("chan=clear");
    for (double gap = 0; gap < 2000; gap += 10, air.t += 10)
        CHECK(gap < 300 || words(level, air.t, false, false, 0).rfind("chan=clear", 0) != 0,
              "clear %.0f ms after a quiet feed stopped", gap);
    feed(200, 1);
    feed(600, 0);  // digital zeros: a muted receiver
    is("chan=unknown why=no-audio");
    CHECK(words(level, air.t, false, true, 0) == "chan=busy", "a frame arriving on a muted feed: busy");
    feed(500, 1);
    is("chan=unknown why=tx", true);   // a frame of ours, or a hold
    is("chan=unknown why=tx", true, true);
    level.local_tx(true, air.t);       // another transmitter: the detector hears nothing
    feed(1000, 1);
    is("chan=unknown why=tx");
    level.local_tx(false, air.t);
    is("chan=unknown why=tx");         // the receiver recovers
    feed(600, 1);
    is("chan=clear");
    level.local_tx(false, air.t, true);  // a frame of ours on the air, no LOCAL-TX
    level.local_tx(false, air.t + 10);
    feed(100, 1);
    is("chan=unknown why=tx");         // 250 ms of recovery, blocks heard or not
    al::Level off(0);
    CHECK(words(off, 0, false, false, 0) == "chan=unknown why=off", "detector off");
}

// A controller whose detector hears `snr` of a 2400 Bd PSK (none below -100), and no far station.
struct Call {
    al::Controller ctl;
    Air air{21};
    Source s{Kind::psk110, 9};
    double snr = -200;
    std::vector<double> keyed;
    std::vector<std::string> failed;
    static al::Config cfg() {
        al::Config c;
        c.self = "TSA";
        c.busy_max_ms = 10000;
        c.retry_jitter_ms = 0;
        return c;
    }
    Call() : ctl(cfg()) {}
    void run(double ms) {
        double tx_end = -1;
        air.run(ms, snr > -100 ? &s : nullptr, snr, 1, [&] {
            tell(ctl, air.level, air.t, 0);
            ctl.tick(air.t);
            if (auto w = ctl.take_tx(air.t)) {
                keyed.push_back(air.t);
                tx_end = air.t + 10;
            }
            if (tx_end >= 0 && air.t >= tx_end) {
                ctl.on_tx_done(air.t);
                tx_end = -1;
            }
            for (auto& e : ctl.take_events())
                if (e.kind == al::Event::FAILED) failed.push_back(e.text);
        });
    }
    void busy_channel() {
        run(8000);
        snr = 10;
        run(40000);  // longer than the floor of before took to follow it
    }
};

// The order on the first channel of a round (VISIT): one call with no listen, and the next channel listens.
template <class C>
auto order_visit(C& c, double t, int) -> decltype(c.link_override("TSB", t, "", 0.0, 6000.0), void()) {
    c.link_override("TSB", t, "", 0, 6000);
}
template <class C>
void order_visit(C&, double, long) {}

void override_visit() {
    std::printf("the operator's order on the first channel of a round:\n");
    Call c;
    c.busy_channel();
    const double t0 = c.air.t;
    order_visit(c.ctl, c.air.t, 0);
    c.run(15000);
    CHECK(c.keyed.size() == 1 && c.keyed[0] - t0 < 100, "one call, with no listening first (%zu keyed)", c.keyed.size());
    CHECK(c.failed.size() == 1 && c.failed[0] == "no response (1 call)", "and no retry");
    c.ctl.link("TSB", c.air.t);
    c.run(15000);
    CHECK(c.keyed.size() == 1 && c.failed.size() == 2, "the next channel listens (%zu keyed)", c.keyed.size());
}

void override_one_call() {
    std::printf("the operator's order, for one call:\n");
    {
        Call c;
        c.busy_channel();
        c.ctl.link("TSB", c.air.t);
        c.run(15000);
        CHECK(c.keyed.empty() && c.failed.size() == 1, "a plain call waits and fails (%zu keyed)", c.keyed.size());
        const double t0 = c.air.t;
        order(c.ctl, "TSB", c.air.t, 0);
        c.run(15000);
        CHECK(c.keyed.size() == 2, "the ordered call and its retry key (%zu)", c.keyed.size());
        CHECK(!c.keyed.empty() && c.keyed[0] - t0 < 100, "with no listening first");
        CHECK(c.failed.size() == 2 && c.failed.back().rfind("no response", 0) == 0, "and ends with no response");
        // What a round does after no answer: a plain call, here or on the next channel. It listens.
        const size_t before = c.keyed.size();
        c.ctl.link("TSB", c.air.t);
        c.run(15000);
        CHECK(c.keyed.size() == before, "the next call listens: the order ended with its call");
        CHECK(c.failed.size() == 3 && c.failed.back() == "channel busy", "and fails busy");
    }
    {
        // Another peer's call is not ordered by it, and a release ends it.
        Call c;
        c.busy_channel();
        order(c.ctl, "TSB", c.air.t, 0);
        c.ctl.link("TSC", c.air.t);
        c.run(40000);
        CHECK(c.keyed.size() == 2, "only the ordered call keys (%zu)", c.keyed.size());
    }
    {
        // A hold (our station's other transmitter) is not passed, and an order released while it waits is gone.
        Call c;
        c.run(8000);
        c.ctl.hold(c.air.t);
        order(c.ctl, "TSB", c.air.t, 0);
        c.run(3000);
        CHECK(c.keyed.empty(), "nothing keys over our own transmitter");
        c.ctl.release("TSB", c.air.t);
        c.ctl.unhold(c.air.t);
        c.snr = 10;
        c.run(3000);
        c.ctl.link("TSB", c.air.t);
        c.run(15000);
        CHECK(c.keyed.empty(), "released: the next call listens (%zu keyed)", c.keyed.size());
    }
    {
        // A frame the station's gates refuse (EMCON) ends it.
        Call c;
        c.busy_channel();
        order(c.ctl, "TSB", c.air.t, 0);
        c.air.run(100, &c.s, 10, 1, [&] { c.ctl.tick(c.air.t); });
        CHECK(c.ctl.take_tx(c.air.t).has_value(), "the frame is handed over");
        c.ctl.on_tx_failed(c.air.t, "EMCON");
        c.ctl.link("TSB", c.air.t);
        c.run(15000);
        CHECK(c.keyed.empty(), "after EMCON the next call listens");
    }
    {
        // Withdrawn (the client that gave it is gone): the call waiting listens.
        Call c;
        c.busy_channel();
        c.ctl.hold(c.air.t);
        order(c.ctl, "TSB", c.air.t, 0);
        withdraw(c.ctl, 0);
        c.ctl.unhold(c.air.t);
        c.run(15000);
        CHECK(c.keyed.empty(), "withdrawn: never keyed (%zu)", c.keyed.size());
    }
}

// A dial change: nothing of the old channel counts for the new one, and a call on a quiet one waits no longer
// than the feed's delay and Twt.
void dial_change() {
    std::printf("a dial change:\n");
    for (const char* key : {"", "B"}) {
        // A quiet new channel: the call keys FEED_STALL_MS and Twt after the change.
        Call c;
        c.run(8000);
        const double at = c.air.t;
        retune(c.air.level, key, at, 0);
        c.ctl.dial_changed(at);
        c.ctl.link("TSB", at);
        c.run(6000);
        CHECK(!c.keyed.empty() && c.keyed[0] - at <= al::FEED_STALL_MS + c.cfg().twt_ms + 30,
              "key \"%s\": keyed %.0f ms after the change", key, c.keyed.empty() ? -1 : c.keyed[0] - at);
        CHECK(!c.keyed.empty() && c.keyed[0] - at >= al::FEED_STALL_MS + c.cfg().twt_ms - 30, "and not before");
    }
    for (Kind k : SIGNALS)
        for (const char* key : {"", "B"}) {
            // A loud old channel (noise 20 dB up), then a signal 10 dB over a quiet one, so under the old floor.
            Air air(17);
            Source s(k, 5);
            air.run(10000, nullptr, 0, 10, [] {});
            retune(air.level, key, air.t, 0);
            // Never clear; voice has real pauses, and none may be long enough for a call.
            double run_ms = 0, longest = 0;
            air.run(20000, &s, 10, 1, [&] {
                const std::string w = words(air.level, air.t, false, false, 0);
                const bool clear = w.empty() ? !occupied(air.level, air.t, 0) : w.rfind("chan=clear", 0) == 0;
                run_ms = clear ? run_ms + 10 : 0;
                longest = std::max(longest, run_ms);
            });
            CHECK(longest < (k == Kind::voice ? 2000 : 10), "%s under the old floor, key \"%s\": clear %.0f ms",
                  name(k), key, longest);
        }
    {
        // A place with no name leaves no floor behind under the last name.
        Air air(20);
        air.run(5000, nullptr, 0, 1, [] {});
        retune(air.level, "A", air.t, 0);
        air.run(5000, nullptr, 0, 1, [] {});
        retune(air.level, "", air.t, 0);
        air.run(5000, nullptr, 0, 10, [] {});  // an unnamed place with 20 dB more noise
        retune(air.level, "B", air.t, 0);
        air.run(5000, nullptr, 0, 1, [] {});
        retune(air.level, "A", air.t, 0);
        const double share = air.busy_share(20000, nullptr, 0);
        CHECK(share < 0.15, "back on A after an unnamed place: busy %.3f", share);
    }
    {
        // A quiet new channel is unknown until the delay and 1 s of its own blocks, then clear.
        Air air(18);
        air.run(10000, nullptr, 0, 10, [] {});
        const double at = air.t;
        retune(air.level, "", at, 0);
        double first = -1;
        air.run(6000, nullptr, 0, 1, [&] {
            if (first < 0 && words(air.level, air.t, false, false, 0).rfind("chan=clear", 0) == 0) first = air.t - at;
        });
        CHECK(first >= al::FEED_STALL_MS + 1000 - 10 && first <= al::FEED_STALL_MS + 1200, "first clear at %.0f ms", first);
    }
}

// A receiver turned low: many samples are near zero, and it is still audio, not a mute.
void quiet_audio() {
    std::printf("quiet audio is heard:\n");
    for (double gain : {0.3, 0.1, 0.03}) {
        Air air(21);
        air.run(5000, nullptr, 0, gain, [] {});
        const std::string w = words(air.level, air.t, false, false, 0);
        CHECK(w.empty() || w.rfind("chan=clear", 0) == 0, "noise at %.2f of full: %s", gain, w.c_str());
    }
}

// Audio that may be late, a hold's owed block, and a start on a signal.
void late_and_start() {
    std::printf("late audio, a hold's block, a start on a signal:\n");
    // After a dial change and after another transmitter's key, nothing reads clear while the controller does not
    // count the silence.
    for (bool dial : {true, false}) {
        Call c;
        c.run(8000);
        CHECK(status(c.air.level, c.ctl, c.air.t, false, 0).rfind("chan=clear", 0) == 0, "clear before");
        if (dial) {
            retune(c.air.level, "", c.air.t, 0);
            c.ctl.dial_changed(c.air.t);
        } else {
            c.air.level.local_tx(true, c.air.t);
            c.run(1000);
            c.air.level.local_tx(false, c.air.t);
            c.ctl.own_key_over(c.air.t);
        }
        const double at = c.air.t;
        double first = -1;
        c.air.run(4000, nullptr, 0, 1, [&] {
            tell(c.ctl, c.air.level, c.air.t, 0);
            c.ctl.tick(c.air.t);
            if (first < 0 && status(c.air.level, c.ctl, c.air.t, false, 0).rfind("chan=clear", 0) == 0) first = c.air.t - at;
        });
        // After a key the spectrum test has its 1 s of blocks 250 ms after it at the earliest.
        CHECK(first >= (dial ? al::FEED_STALL_MS : 1250) - 10, "%s: first clear %.0f ms after",
              dial ? "dial change" : "key over", first);
    }
    {
        Call c;
        c.run(8000);
        CHECK(status(c.air.level, c.ctl, c.air.t, true, 0) == "chan=unknown why=no-audio", "a block owed: not clear");
    }
    // A new ale-link on a signal: unknown, then busy, and never clear.
    for (Kind k : {Kind::carrier, Kind::fsk, Kind::ale, Kind::psk110, Kind::psk1200})
        for (double snr : {6.0, 20.0}) {
            Air air(19);
            Source s(k, 5);
            double clear_at = -1, busy_at = -1;
            air.run(60000, &s, snr, 1, [&] {
                const std::string w = words(air.level, air.t, false, false, 0);
                const bool clear = w.empty() ? !occupied(air.level, air.t, 0) : w.rfind("chan=clear", 0) == 0;
                if (clear && clear_at < 0) clear_at = air.t;
                if (w.rfind("chan=busy", 0) == 0 && busy_at < 0) busy_at = air.t;
            });
            CHECK(clear_at < 0, "%s at %.0f dB from the start: clear at %.0f ms", name(k), snr, clear_at);
            CHECK(busy_at >= 0 && busy_at <= 1200, "%s at %.0f dB from the start: busy at %.0f ms", name(k), snr, busy_at);
        }
}

// A feed of zeros: the display says unknown, and the decision is the one of before (a call waits for receive
// sound, a HOLD is granted).
void zeros_feed() {
    std::printf("ten seconds of zeros:\n");
    Air air(22);
    air.run(10000, nullptr, 0, 0, [] {});
    const std::string w = words(air.level, air.t, false, false, 0);
    CHECK(w.empty() || w == "chan=unknown why=no-audio", "display: %s", w.c_str());
    CHECK(!occupied(air.level, air.t, 0), "the detector adds no refusal");
    al::Controller ctl(Call::cfg(), air.t);
    ctl.expect_sound();  // as ale-link: zeros are not sound
    int keyed = 0;
    std::vector<std::string> failed;
    const auto step = [&] {
        tell(ctl, air.level, air.t, 0);
        ctl.tick(air.t);
        keyed += bool(ctl.take_tx(air.t));
        for (auto& e : ctl.take_events())
            if (e.kind == al::Event::FAILED) failed.push_back(e.text);
    };
    ctl.link("TSB", air.t);
    air.run(15000, nullptr, 0, 0, step);
    CHECK(keyed == 0 && failed.size() == 1 && failed[0].rfind("no receive sound", 0) == 0, "no call, as before");
    ctl.hold(air.t);
    air.run(1000, nullptr, 0, 0, step);
    CHECK(ctl.held(), "a hold is granted, as before");
}

// The two-station stand of 2027-01-02: its air has no noise, so the receive audio is digital zeros until the far
// station's 110A (12 s, RMS about 7700). A level floor taken from the first block heard IS the signal: the channel
// read clear 7 s into it, at this station's own dial change, and it went on the air over the far station.
void stand_110a() {
    std::printf("a strong 110A out of digital silence, a dial change or a start in it:\n");
    constexpr double SNR = 29.4;  // RMS about 7700 against the noise figure this file scales by
    // mode 0: a dial change 7 s into the signal; 1: ale-link starts there; 2: the stand's own way, a burst before
    // this one (a level floor learned from it), zeros, and a call asked just as the next burst begins.
    for (int mode : {0, 1, 2}) {
        Air air(23);
        Source sig(Kind::psk110, 5);
        al::Config cfg = Call::cfg();
        std::unique_ptr<al::Controller> ctl;
        bool playing = false;
        const auto make = [&] {
            ctl = std::make_unique<al::Controller>(cfg, air.t);
            ctl->expect_sound();  // as ale-link: zeros are not sound
        };
        make();
        double clear_ms = 0, keyed_at = -1, tx_end = -1;
        bool count = false;
        const auto step = [&] {
            if (playing) ctl->sound(air.t);
            tell(*ctl, air.level, air.t, 0);
            ctl->tick(air.t);
            if (ctl->take_tx(air.t)) {
                if (keyed_at < 0) keyed_at = air.t;
                tx_end = air.t + 10;
            }
            if (tx_end >= 0 && air.t >= tx_end) {
                ctl->on_tx_done(air.t, true);
                tx_end = -1;
            }
            ctl->take_events();
            const std::string w = words(air.level, air.t, false, false, 0);
            const bool clear = w.empty() ? !occupied(air.level, air.t, 0) : w.rfind("chan=clear", 0) == 0;
            clear_ms += count && clear ? 10 : 0;
        };
        air.run(3000, nullptr, 0, 0, step);  // digital silence
        if (mode == 2) {
            playing = true;
            air.run(8000, &sig, SNR, 0, step);
            playing = false;
            air.run(5000, nullptr, 0, 0, step);
        }
        playing = true;
        count = true;
        if (mode == 0) {
            air.run(7000, &sig, SNR, 0, step);
            retune(air.level, "", air.t, 0);
            ctl->dial_changed(air.t);
        } else if (mode == 1) {
            air.run(7000, &sig, SNR, 0, [] {});
            air.level = al::Level(4.0);  // ale-link starts here
            make();
        } else {
            air.run(150, &sig, SNR, 0, step);
        }
        ctl->link("TSB", air.t);
        air.run(5000, &sig, SNR, 0, step);
        playing = false;
        const double end = air.t;
        count = false;
        air.run(10000, nullptr, 0, 0, step);
        const char* what = mode == 0 ? "a dial change" : mode == 1 ? "a start" : "a second burst";
        CHECK(clear_ms == 0, "%s in it: read clear for %.0f ms of the signal", what, clear_ms);
        CHECK(keyed_at < 0 || keyed_at >= end, "%s in it: keyed %.0f ms before the signal ended", what, end - keyed_at);
    }
}

}  // namespace

int main(int argc, char** argv) {
    const bool only_table = argc > 1 && !std::strcmp(argv[1], "--table");
    table(!only_table);
    if (only_table) return 0;
    steady();
    at_the_start();
    noise_and_end();
    unknown_is_not_clear();
    channel_words();
    dial_change();
    late_and_start();
    quiet_audio();
    override_one_call();
    override_visit();
    zeros_feed();
    stand_110a();
    if (failures) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}
