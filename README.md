# mARScom link

The link layer owns 2G and 3G ALE codecs and endpoints, link quality, the STANAG 5066 node and simulated channel, SIS, CAS, DTS, ARQ and rate control. Its C++ dependency on [mARScom-modem](https://github.com/Alex-Pennington/mARScom-modem) is header-only. No Phoenix or Greybeard checkout is needed for this build.

## File receiver timestamps

`ale-rx` reports `sample` at the exclusive end of the winning 3,136-sample
demodulator window, corrected for frequency-shifter delay. Its `t` field
is the same 8 kHz position rounded to milliseconds. Test loss in the
half-open interval `[sample - 3136, sample)`. The demodulator estimates
symbol alignment, so the reported window can differ from generator truth.
The scanner and engine retain their input-block timing for live cues.
No search grid, branch selection, hold interval or reply timing changes.

The reader stops at the declared end of the WAV data chunk. A trailing
metadata chunk cannot produce additional words. An incomplete sample
or a truncated data chunk fails the command. Discard output on failure.

The short CTest covers these boundaries and raw input shifted by 19 samples. For
a before/after comparison, pass a reader from Link `576207b3` to the same
test. It covers four seeds at nominal +26 and −3 dB, hard and soft, three
loss placements, clean PCM and two block alignments. It checks all fields
other than time for exact equality, a half-symbol timing tolerance on the
candidate and whether a 5 ms gap actually overlaps the first word.

```sh
python3 -IB tests/ale_rx_timing_test.py build/make_ale_wav build/ale-rx \
  --compare /path/to/prior/ale-rx
```

## Combining repeated words

`ale-rx`, `ale-multi` and `ale-link` take `--combine LIST` (4, 8, 16), off by default and receive
only. A scanning call repeats one word; the receiver also sums the tone energies of the last K
words, symbol by symbol, on every `--offsets` branch and decodes the sum. It reports TO, TIS and
TWAS words that repeat, and only after the per-word receiver has decoded nothing for 16 word
periods. The design is from
[hermes-radio-daemon](https://github.com/Rhizomatica/hermes-radio-daemon/blob/441abfec0936fc012ad1ac9be6af4975e2fcfd17/docs/ALE-DESIGN.md)
(sections 14.5 and 16); see [ale_combine.h](src/ale_combine.h).

A JSON line from such a word has `"combined":K` and no signal measurements. `ale-link` only logs
it, while idle: it never reaches the link controller, so it starts no handshake and marks no
channel busy.

## Build and test offline

Use Linux, CMake 3.20+, a C++20 compiler, Python 3.12 and the modem checkout beside this one. From the link repository run

```sh
cmake -S . -B build -DMARSCOM_MODEM=../mARScom-modem -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

The 18 CTests include ALE word timing, handshakes, LQA, signal measurements, 3G pipe input, SIS, DTS and two simulated nodes. The optional packet dissection check needs tshark. For longer channel impairment tests run

```sh
export S5066_NODE="$PWD/build/s5066-node" S5066_CHANNEL="$PWD/build/s5066-channel"
python3 -IB tests/test_s5066_link.py
python3 -IB tests/test_s5066_arq.py
```

Station adapters such as ale_ctl.py and arq_ctl.py still need the host's service tables and controller callbacks. Run their integration tests through the [assembled pair](https://github.com/Alex-Pennington/mARScom/blob/main/history/phases/PHASE3.md). The controller retains radio authority. The network client retains delivery policy. A local send or node confirmation never implies operator receipt.

## SIS receive capacity

[STANAG 5066 v1.2 A.2.1.3(4–7)](http://www.n2ckh.com/MARS_ALE_FORUM/S5066AnnexA_v1_2.pdf#page=7) sets the general-purpose request MTU to 2048 bytes. Traffic received by radio shall “be delivered to clients regardless of size”. [A.2.1.9(1,3)](http://www.n2ckh.com/MARS_ALE_FORUM/S5066AnnexA_v1_2.pdf#page=13) uses an indication at the destination SAP. A.2.2.21 and A.2.2.28.3 allow this adapter to carry 65522 U_PDU bytes in one indication for ARQ or non-ARQ broadcast. The two-byte primitive size includes 13 bytes of fields. Mode 3 needs block lists and remains unsupported.

[The Python server](tools/sis.py) preserves the request limit and refuses an indication beyond the representable size as a whole. It never forwards a prefix or synthesizes multiple deliveries. The slow-reader limit accommodates a full primitive and its five-byte header. [Socket tests](tests/test_sis.py) cover the request boundary, the largest indication and a healthy delivery after refusal.

## Source and license

Extracted from [greybeard-ale-public at 9e790b61](https://github.com/Alex-Pennington/greybeard-ale-public/tree/9e790b613d5d88330b50681082e6b70f83ca57d8) with unchanged src, tests, tools and third_party paths. See [GPLv3](LICENSE) and the [openALE provenance](third_party/openALE/README.md) including the [MIT notice](third_party/openALE/LICENSE) and GPL Golay table.
