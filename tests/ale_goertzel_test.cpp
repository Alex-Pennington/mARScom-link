// SPDX-License-Identifier: GPL-3.0-or-later
// goertzel_tones() must give goertzel_power()'s result for each tone, bit for bit.
#include "Modem/ale2g_modem.h"
#include "FSK/ale_waveform.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

namespace ale {
namespace ALE2GModem {
struct GoertzelTonesTest {
    static bool same(const int16_t* block) {
        float all[NUM_TONES];
        Demodulator::goertzel_tones(block, all);
        for (uint8_t r = 0; r < NUM_TONES; ++r) {
            const float one = Demodulator::goertzel_power(block, static_cast<float>(TONE_FREQS_HZ[r]));
            if (std::memcmp(&one, &all[r], sizeof one)) {
                std::fprintf(stderr, "tone %u: %a alone, %a together\n", r, one, all[r]);
                return false;
            }
        }
        return true;
    }
};
}  // namespace ALE2GModem
}  // namespace ale

int main() {
    std::mt19937 rng(9);
    int16_t b[ale::SAMPLES_PER_SYMBOL];
    for (int k = 0; k < 20000; ++k) {
        // Silence, noise at every level up to full scale, full-scale square waves, and tones with noise.
        const int amp = k % 4 == 0 ? 0 : 1 << (k / 4 % 16);
        std::uniform_int_distribution<int> noise(-amp, amp - (amp ? 1 : 0));
        const double w = 2 * 3.14159265358979 * (300 + k % 3000) / 8000;
        for (uint32_t n = 0; n < ale::SAMPLES_PER_SYMBOL; ++n) {
            double x = k % 4 == 2 ? (n / (1 + k % 16) % 2 ? 32767 : -32768) : noise(rng);
            if (k % 4 == 3) x = x / 2 + 16000 * std::sin(w * n);
            b[n] = static_cast<int16_t>(std::lround(std::fmin(32767, std::fmax(-32768, x))));
        }
        if (!ale::ALE2GModem::GoertzelTonesTest::same(b)) return 1;
    }
    return 0;
}
