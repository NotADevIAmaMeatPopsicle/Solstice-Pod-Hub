# Solstice Pod Hub

The central guide and documentation portal for reclaiming retired **Mersive Solstice Pod Gen3 (`SP8096` / `APQ8096`)** hardware across Android 15 TV, Mainline Linux `6.12` LTS, OpenPod, and Pod Patcher.

**[Live Documentation Site](https://notadeviamameatpopsicle.github.io/Solstice-Pod-Hub/)**

<p>
  <img src="https://img.shields.io/badge/Hardware-SP8096_%2F_MER--6641-2f6f55?style=flat" alt="Hardware SP8096" height="18">
  <img src="https://img.shields.io/badge/Android-15_%2F_LOS_22.2-2ea44f?style=flat" alt="Android 15" height="18">
  <img src="https://img.shields.io/badge/Linux-Mainline_6.12_LTS-2274c7?style=flat" alt="Mainline Linux 6.12" height="18">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache--2.0-blue?style=flat" alt="License Apache-2.0" height="18"></a>
</p>

**[Live Site](https://notadeviamameatpopsicle.github.io/Solstice-Pod-Hub/)** · **[Start Here](docs/index.html)** · **[Hardware](docs/hardware.html)** · **[Android 15 TV](docs/android.html)** · **[Linux 6.12 & Cluster](docs/linux.html)** · **[Tools & OpenPod](docs/tools.html)** · **[3D Enclosure](docs/enclosure.html)** · **[Safety & FAQ](docs/safety.html)**

## Ecosystem Repositories

| Repository | Purpose | Latest Tag / Status |
| :--- | :--- | :--- |
| **[Pod-Patcher](https://github.com/NotADevIAmaMeatPopsicle/Pod-Patcher)** | Cross-platform Rust GUI flasher, keep-data upgrader, backup/restore tool, Android TV & Linux/Docker app picker | **[`v0.2.2`](https://github.com/NotADevIAmaMeatPopsicle/Pod-Patcher/releases/tag/v0.2.2)** |
| **[Solstice-Pod-Android](https://github.com/NotADevIAmaMeatPopsicle/Solstice-Pod-Android)** | Reproducible Android 15 (LineageOS 22.2) TV port (`4K@60`, HDMI-CEC, tuned clocks/thermals, `0001-0028` patches) | **[`v0.2.0`](https://github.com/NotADevIAmaMeatPopsicle/Solstice-Pod-Android/releases/tag/v0.2.0)** |
| **[Solstice-Pod-Linux](https://github.com/NotADevIAmaMeatPopsicle/Solstice-Pod-Linux)** | Mainline Linux `6.12.22` LTS kernel/DTS port, `TC358840` 1080p60 + `QUAT_MI2S` HDMI-IN capture, 5-Pod cluster, prebuilt Debian 12 images | **[`linux-v0.1.1`](https://github.com/NotADevIAmaMeatPopsicle/Solstice-Pod-Linux/releases/tag/linux-v0.1.1)** |
| **[OpenPod](https://github.com/NotADevIAmaMeatPopsicle/OpenPod)** | Self-contained Android TV (`io.openpod.tv`) wireless screen sharing, scan-and-join QR, Touchless Markup, signage, calendar, and Home Assistant MQTT APK | **[`v1.0.0`](https://github.com/NotADevIAmaMeatPopsicle/OpenPod/releases/tag/v1.0.0)** |

## Site Pages (`docs/`)

- `docs/index.html`: Start Here overview, use-case chooser cards, safe-start workflow, and repo links
- `docs/hardware.html`: `Inforce MER-6641` / `SP8096` teardown, PCB photos, `P9` UART / `SW1` continuity readings, eMMC & USB 3.0 storage notes
- `docs/android.html`: Android 15 TV bring-up, tuned performance/stress test numbers, and media codec notes
- `docs/linux.html`: Debian 12 stable baseline, live `TC358840` HDMI-IN pipeline, 5-Pod cluster showcase, and experimental CPU OPP / Ubuntu 26.04 tracks
- `docs/tools.html`: Pod Patcher walkthrough and OpenPod Android TV wireless collaboration guide
- `docs/enclosure.html` & `docs/downloads/c64c-d2/`: Ruler-calibrated PCB & heatsink measurements plus SLA resin Variation D2 (1986 C64C wedge) STL files and parametric CAD generator
- `docs/safety.html`: Enclosure teardown, `VOL-` (`S3`) fastboot recovery, `persist`/`modem`/`bt_firmware` backup rules, and technical FAQ
