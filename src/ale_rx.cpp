// SPDX-License-Identifier: GPL-3.0-or-later
//
// ale-rx — headless 2G ALE receiver, one channel of audio.
//
// Reads 8 kHz mono 16-bit audio (a WAV file, or raw little-endian samples on
// stdin) and prints one JSON line per decoded ALE word on stdout.
//
// The demodulator is openALE's (third_party/openALE, MIT).

#include "ale_receiver.h"
#include "Codec/ale_decoder.h"

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

constexpr size_t CHUNK = 64;  // one symbol

void usage() {
    std::fprintf(stderr,
        "usage: ale-rx [--raw] [--offsets LIST] [--max-fec N] [FILE|-]\n"
        "  FILE           8 kHz mono 16-bit PCM WAV (default: stdin)\n"
        "  --raw          input is headerless s16le 8 kHz mono (default for stdin)\n"
        "  --offsets LIST frequency offsets to search, Hz, comma-separated\n"
        "                 (default 0,-125,125,-250,250,-375,375,-500,500; \"0\" = no search)\n"
        "  --max-fec N    drop words needing more than N Golay corrections, both halves\n"
        "                 together (0..24, default 3; hard decoding never exceeds 6)\n"
        "  --soft         soft decisions: tone-power likelihoods, soft (Chase) Golay\n"
        "                 and a soft quality gate in place of the unanimous-vote gate\n"
        "  --combine LIST receive only: also sum the last 4, 8 or 16 words (a list) and decode\n"
        "                 the sum, for a weak repeated word; such a line has \"combined\":K\n"
        "output: one JSON object per decoded word, on stdout\n");
}

uint32_t le32(const unsigned char* p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
uint16_t le16(const unsigned char* p) { return p[0] | p[1] << 8; }

// Read exactly n bytes unless EOF. Returns bytes read.
size_t read_full(FILE* f, void* buf, size_t n) {
    size_t got = 0;
    while (got < n) {
        size_t r = std::fread(static_cast<char*>(buf) + got, 1, n - got, f);
        if (r == 0) break;
        got += r;
    }
    return got;
}

// Skip a RIFF/WAVE header, leaving f at the start of the data chunk.
bool open_wav(FILE* f, const char* name, uint32_t& data_bytes) {
    unsigned char h[12];
    if (read_full(f, h, 12) != 12 || std::memcmp(h, "RIFF", 4) || std::memcmp(h + 8, "WAVE", 4)) {
        std::fprintf(stderr, "ale-rx: %s: not a RIFF/WAVE file\n", name);
        return false;
    }
    const uint32_t riff = le32(h + 4);
    if (riff < 4) return false;
    uint64_t remaining = riff - 4;  // already consumed WAVE
    bool fmt_ok = false;
    for (;;) {
        unsigned char c[8];
        if (remaining < 8 || read_full(f, c, 8) != 8) {
            std::fprintf(stderr, "ale-rx: %s: no data chunk\n", name);
            return false;
        }
        const uint32_t len = le32(c + 4);
        uint64_t skip = uint64_t(len) + (len & 1);
        if (skip > remaining - 8) {
            std::fprintf(stderr, "ale-rx: %s: chunk exceeds RIFF length\n", name);
            return false;
        }
        remaining -= 8 + skip;
        if (!std::memcmp(c, "fmt ", 4)) {
            unsigned char fmt[16];
            if (fmt_ok || len < sizeof fmt || read_full(f, fmt, sizeof fmt) != sizeof fmt) return false;
            skip -= sizeof fmt;
            uint16_t format = le16(&fmt[0]), ch = le16(&fmt[2]), bits = le16(&fmt[14]);
            uint32_t rate = le32(&fmt[4]);
            if (format != 1 || ch != 1 || bits != 16 || rate != gale::AUDIO_RATE) {
                std::fprintf(stderr,
                    "ale-rx: %s: need PCM mono 16-bit 8000 Hz, got format %u, %u ch, %u bit, %u Hz\n",
                    name, format, ch, bits, rate);
                return false;
            }
            fmt_ok = true;
        } else if (!std::memcmp(c, "data", 4)) {
            if (!fmt_ok) {
                std::fprintf(stderr, "ale-rx: %s: data before fmt\n", name);
                return false;
            }
            if (len & 1) {
                std::fprintf(stderr, "ale-rx: %s: incomplete PCM sample\n", name);
                return false;
            }
            data_bytes = len;
            return true;
        }
        // Skip unknown chunks or extra fmt fields, including RIFF padding.
        unsigned char junk[4096];
        while (skip) {
            const size_t n = std::min<uint64_t>(skip, sizeof junk);
            if (read_full(f, junk, n) != n) return false;
            skip -= n;
        }
    }
}

void print_word(const ale::ALEWord& w, uint64_t sample, double offset_hz) {
    std::printf("{\"t\":%.3f,\"sample\":%" PRIu64 ",\"type\":\"%s\",\"chars\":\"%s\","
                "\"word\":\"%06x\",\"offset_hz\":%.0f,\"fec\":%u,\"votes\":%u,\"sinad\":%.1f,"
                "\"signal_sinad_score\":%u,\"signal_sinad_valid\":%s,"
                "\"uncorrectable\":%s}\n",
                static_cast<double>(sample) / gale::AUDIO_RATE, sample,
                ale::WordParser::word_type_name(w.type), gale::json_chars(w).c_str(), gale::word24(w),
                offset_hz, w.fec_errors, w.unanimous_votes, w.sinad_db, w.signal_sinad_score,
                w.signal_sinad_score != 31 ? "true" : "false",
                w.golay_uncorrectable ? "true" : "false");
    std::fflush(stdout);
}

void print_combined(const ale::ALEWord& w, uint64_t sample, double offset_hz, unsigned k) {
    std::printf("{\"t\":%.3f,\"sample\":%" PRIu64 ",\"type\":\"%s\",\"chars\":\"%s\","
                "\"word\":\"%06x\",\"offset_hz\":%.0f,\"fec\":%u,\"votes\":%u,\"combined\":%u}\n",
                static_cast<double>(sample) / gale::AUDIO_RATE, sample,
                ale::WordParser::word_type_name(w.type), gale::json_chars(w).c_str(), gale::word24(w),
                offset_hz, w.fec_errors, w.unanimous_votes, k);
    std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
    bool raw = false;
    const char* path = nullptr;
    std::vector<double> offsets = gale::default_offsets();
    unsigned max_fec = 3;
    std::vector<unsigned> combine;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--raw")) raw = true;
        else if (!std::strcmp(argv[i], "--soft")) ale::ALEDecoder::set_soft_combining(true);
        else if (!std::strcmp(argv[i], "--combine") && i + 1 < argc) {
            if (!gale::parse_combine(argv[++i], combine)) {
                std::fprintf(stderr, "ale-rx: --combine takes 4, 8, 16 or a list of them\n");
                return 2;
            }
        }
        else if (!std::strcmp(argv[i], "--max-fec") && i + 1 < argc) {
            char* end = nullptr;
            long v = std::strtol(argv[++i], &end, 10);
            if (*end || v < 0 || v > 24) {
                std::fprintf(stderr, "ale-rx: --max-fec takes 0..24\n");
                return 2;
            }
            max_fec = static_cast<unsigned>(v);
        }
        else if (!std::strcmp(argv[i], "--offsets") && i + 1 < argc) {
            if (!gale::parse_offsets(argv[++i], offsets)) {
                std::fprintf(stderr, "ale-rx: bad --offsets list (comma-separated Hz, each within ±1500)\n");
                return 2;
            }
        }
        else if (!std::strcmp(argv[i], "-h") || !std::strcmp(argv[i], "--help")) { usage(); return 0; }
        else if (!path) path = argv[i];
        else { usage(); return 2; }
    }

    FILE* f = stdin;
    if (path && std::strcmp(path, "-")) {
        f = std::fopen(path, "rb");
        if (!f) {
            std::fprintf(stderr, "ale-rx: %s: %s\n", path, std::strerror(errno));
            return 1;
        }
    } else {
        raw = true;
        path = "stdin";
    }
    uint32_t remaining = 0;
    if (!raw && !open_wav(f, path, remaining)) return 1;

    gale::AleReceiver rx(offsets, max_fec, print_word, gale::AleReceiver::WordTime::DecodeWindowEnd);

    if (!combine.empty()) rx.set_combine(combine, print_combined);

    int16_t buf[CHUNK];
    unsigned char bytes[CHUNK * 2];
    for (;;) {
        // A WAV can have additional non-audio chunks after the PCM.
        const size_t want = raw ? sizeof bytes : std::min<size_t>(remaining, sizeof bytes);
        const size_t got = read_full(f, bytes, want);
        if ((got & 1) || (!raw && got != want)) {
            std::fprintf(stderr, "ale-rx: %s: incomplete audio data\n", path);
            return 1;
        }
        if (!got) break;
        if (!raw) remaining -= got;
        const size_t n = got / 2;
        for (size_t i = 0; i < n; ++i)
            buf[i] = static_cast<int16_t>(le16(bytes + 2 * i));
        rx.push(buf, static_cast<uint32_t>(n));
    }
    rx.finish();
    if (std::ferror(f)) {
        std::fprintf(stderr, "ale-rx: %s: read error\n", path);
        return 1;
    }
    return 0;
}
