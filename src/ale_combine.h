// SPDX-License-Identifier: GPL-3.0-or-later
//
// A receiver that combines repeated words (ale-rx, ale-multi, ale-link --combine). A scanning
// call repeats one word (MIL-STD-188-141B A.5.2.5.1), so the tone energies of the last K words
// are summed, symbol by symbol, before the ordinary decode. It runs beside the per-word
// receiver, receive only, and hears such a call some dB weaker than that receiver does.
//
// Combiner and CombineGate are taken from Rhizomatica/hermes-radio-daemon, modem/ale_engine.cpp
// at commit 441abfec0936fc012ad1ac9be6af4975e2fcfd17 (Combiner, try_combined, Reporter), by
// Rafael Diniz (PU2UIT), Rhizomatica, GPL-3.0-or-later (its LICENSE file; the source file has no
// header of its own). Design: its docs/ALE-DESIGN.md, sections 14.5 and 16.

#pragma once

#include "Codec/ale_decoder.h"
#include "FSK/ale_waveform.h"
#include "Word/ale_word.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

namespace gale {

// --combine's value: a comma-separated list of 4, 8 and 16, each once.
inline bool parse_combine(const char* s, std::vector<unsigned>& out) {
    out.clear();
    const std::string str(s);
    for (size_t start = 0;;) {
        const size_t comma = str.find(',', start);
        const std::string tok = str.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
        const unsigned k = tok == "4" ? 4 : tok == "8" ? 8 : tok == "16" ? 16 : 0;
        if (!k || std::find(out.begin(), out.end(), k) != out.end()) return false;
        out.push_back(k);
        if (comma == std::string::npos) return true;
        start = comma + 1;
    }
}

// One frequency offset's combining receiver: 8 kHz audio in, confirmed words out.
class Combiner {
public:
    explicit Combiner(const std::vector<unsigned>& ks) {
        unsigned most = 0;
        for (unsigned k : ks) {
            sizes_.push_back({k, {}});
            most = std::max(most, k);
        }
        ring_ = most * WORD_SYMS;
        energy_.assign(size_t(PHASES) * ring_ * ale::NUM_TONES, 0.0f);
        for (unsigned v = 0; v < ale::NUM_TONES; ++v)
            coeff_[v] = float(2.0 * std::cos(2.0 * std::acos(-1.0) * ale::SYMBOL_TO_FREQ[v] / ale::SAMPLE_RATE_HZ));
    }

    // hit(word, end, k): K words summed gave `word`, its last symbol ending before sample `end`
    // of this combiner's input, and the same word was accepted a whole number of word periods
    // earlier.
    template <class Hit>
    void push(const int16_t* x, size_t n, Hit&& hit) {
        for (size_t i = 0; i < n; ++i) {
            window_[n_ % SYM] = x[i];
            ++n_;
            if (n_ >= SYM && (n_ - SYM) % STEP == 0) symbol_window(hit);
        }
    }

private:
    static constexpr unsigned SYM = ale::SAMPLES_PER_SYMBOL;
    static constexpr unsigned WORD_SYMS = ale::SYMBOLS_PER_WORD;
    static constexpr uint64_t WORD = uint64_t(WORD_SYMS) * SYM;
    // Symbol timing: a window starts every STEP samples, so 8 phases of the symbol grid.
    static constexpr unsigned PHASES = 8, STEP = SYM / PHASES;
    // Acceptance: at least this many unanimous votes (A.5.2.6.3), Golay correction power 2
    // (power 3 let wrong words through the confirmation in the source's sweep).
    static constexpr unsigned MIN_UNANIMOUS = 33;
    // Confirmation: the same word accepted again a whole number of word periods later,
    // within this many samples; accepted words are kept this many word periods.
    static constexpr uint64_t SLACK = 16, KEEP = 8 * WORD;
    static constexpr size_t KEEP_MAX = 256;

    struct Found {
        uint32_t word;
        uint64_t start;  // symbol-grid sample
    };
    struct Size {
        unsigned k;
        std::vector<Found> found;
    };

    float* energies(unsigned phase, uint64_t symbol) {
        return &energy_[(size_t(phase) * ring_ + symbol % ring_) * ale::NUM_TONES];
    }

    // The symbol window that ends at sample n_ is complete: its tone energies by symbol value.
    template <class Hit>
    void symbol_window(Hit& hit) {
        const uint64_t s0 = n_ - SYM;
        const unsigned phase = unsigned((s0 / STEP) % PHASES);
        const uint64_t symbol = s0 / SYM;
        float q1[ale::NUM_TONES] = {}, q2[ale::NUM_TONES] = {};
        for (unsigned i = 0; i < SYM; ++i) {
            const float s = window_[(s0 + i) % SYM];
            for (unsigned v = 0; v < ale::NUM_TONES; ++v) {
                const float q0 = coeff_[v] * q1[v] - q2[v] + s;
                q2[v] = q1[v];
                q1[v] = q0;
            }
        }
        float* e = energies(phase, symbol);
        for (unsigned v = 0; v < ale::NUM_TONES; ++v)
            e[v] = q1[v] * q1[v] + q2[v] * q2[v] - coeff_[v] * q1[v] * q2[v];
        for (auto& size : sizes_) try_combined(size, phase, symbol, hit);
    }

    // A word of `size.k` combined words ends at symbol `last` of this phase.
    template <class Hit>
    void try_combined(Size& size, unsigned phase, uint64_t last, Hit& hit) {
        const uint64_t span = uint64_t(size.k) * WORD_SYMS;
        if (last + 1 < span) return;
        const uint64_t first = last + 1 - span;
        uint8_t sym[WORD_SYMS];
        float all = 0;
        for (unsigned s = 0; s < WORD_SYMS; ++s) {
            float sum[ale::NUM_TONES] = {};
            for (unsigned w = 0; w < size.k; ++w) {
                const float* e = energies(phase, first + uint64_t(w) * WORD_SYMS + s);
                for (unsigned v = 0; v < ale::NUM_TONES; ++v) sum[v] += e[v];
            }
            sym[s] = uint8_t(std::max_element(sum, sum + ale::NUM_TONES) - sum);
            for (float v : sum) all += v;
        }
        if (all <= 0) return;  // digital silence

        ale::ALEWord word;
        ale::Golay::DecodeResult fec;
        uint8_t unanimous = 0;
        if (!ale::ALEDecoder::decode(sym, word, fec, &unanimous, ale::GolayMode::Mode2_5) || !word.valid ||
            unanimous < MIN_UNANIMOUS)
            return;
        if (word.type != ale::PreambleType::TO && word.type != ale::PreambleType::TIS &&
            word.type != ale::PreambleType::TWAS)
            return;

        const uint32_t raw = (uint32_t(word.type) << 21) | word.raw_payload;
        const uint64_t start = uint64_t(phase) * STEP + first * SYM;
        auto& found = size.found;
        found.erase(std::remove_if(found.begin(), found.end(),
                                   [start](const Found& f) { return f.start + KEEP < start; }),
                    found.end());
        const bool confirmed = std::any_of(found.begin(), found.end(), [&](const Found& f) {
            if (f.word != raw || f.start > start) return false;
            const uint64_t d = start - f.start, r = d % WORD;
            return d + SLACK >= WORD && (r <= SLACK || r + SLACK >= WORD);
        });
        if (found.size() < KEEP_MAX) found.push_back({raw, start});
        if (confirmed) hit(word, n_, size.k);
    }

    std::vector<Size> sizes_;
    size_t ring_ = 0;  // symbols kept per phase
    std::vector<float> energy_;
    float coeff_[ale::NUM_TONES];
    int16_t window_[SYM] = {};
    uint64_t n_ = 0;
};

// Which confirmed words are reported, over every offset and K of one channel. The combining
// window outlasts a call, so its words would read as a new call or a busy channel: one passes
// only when the per-word receiver has decoded nothing for 16 word periods. And a word is
// reported once per run of repeats: again only after 5 s without it.
class CombineGate {
public:
    static constexpr uint64_t QUIET = 16 * uint64_t(ale::SYMBOLS_PER_WORD) * ale::SAMPLES_PER_SYMBOL;
    static constexpr uint64_t HOLD = 5 * uint64_t(ale::SAMPLE_RATE_HZ);

    // `heard`: the per-word receiver has decoded a word, the last at sample `at`.
    bool pass(uint32_t word, uint64_t end, bool heard, uint64_t at) {
        if (heard && end < at + QUIET) return false;
        words_.erase(std::remove_if(words_.begin(), words_.end(),
                                    [end](const Word& w) { return w.last + HOLD < end; }),
                     words_.end());
        for (auto& w : words_)
            if (w.word == word) {
                w.last = std::max(w.last, end);
                return false;
            }
        words_.push_back({word, end});
        return true;
    }

private:
    struct Word {
        uint32_t word;
        uint64_t last;
    };
    std::vector<Word> words_;
};

}  // namespace gale
