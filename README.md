# mARScom link

The link layer owns 2G and 3G ALE codecs and endpoints, link quality, the STANAG 5066 node and simulated channel, SIS, CAS, DTS, ARQ and rate control. Its C++ dependency on [mARScom-modem](https://github.com/Alex-Pennington/mARScom-modem) is header-only. No Phoenix or Greybeard checkout is needed for this build.

## Build and test offline

Use Linux, CMake 3.20+, a C++20 compiler, Python 3.12 and the modem checkout beside this one. From the link repository run

```sh
cmake -S . -B build -DMARSCOM_MODEM=../mARScom-modem -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

The 17 CTests include ALE handshakes, LQA, signal measurements, 3G pipe input, SIS, DTS and two simulated nodes. The optional packet dissection check needs tshark. For longer channel impairment tests run

```sh
export S5066_NODE="$PWD/build/s5066-node" S5066_CHANNEL="$PWD/build/s5066-channel"
python3 -IB tests/test_s5066_link.py
python3 -IB tests/test_s5066_arq.py
```

Station adapters such as ale_ctl.py and arq_ctl.py still need the host's service tables and controller callbacks. Run their integration tests through the [assembled pair](https://github.com/Alex-Pennington/mARScom/blob/main/PHASE3.md). The controller retains radio authority. The network client retains delivery policy. A local send or node confirmation never implies operator receipt.

## Source and license

Extracted from [greybeard-ale-public at 9e790b61](https://github.com/Alex-Pennington/greybeard-ale-public/tree/9e790b613d5d88330b50681082e6b70f83ca57d8) with unchanged src, tests, tools and third_party paths. See [GPLv3](LICENSE) and the [openALE provenance](third_party/openALE/README.md) including the [MIT notice](third_party/openALE/LICENSE) and GPL Golay table.
