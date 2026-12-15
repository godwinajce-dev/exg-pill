# ExG Pod

Phone page and firmware for my ExG Pod (BioAmp EXG Pill + Seeed XIAO nRF52840 + LiPo cell).

## Phone page

https://godwinajce-dev.github.io/exg-pill/

(Replace YOUR-USERNAME with your GitHub username.)

Open it in Chrome on an Android phone, switch Bluetooth on, press **Connect** and pick `ExG-Pod-XXXX`.
It also works in Chrome or Edge on a laptop with Bluetooth. On an iPhone, use the free Bluefy browser app.

## Firmware

Folder: `firmware/exg_pod_lite_nrf52840` (firmware v1.4). Keep its three files together.

1. Arduino IDE 2 > Boards Manager: install **Seeed nRF52 Boards** 1.1.13 (not the "mbed-enabled" one).
2. Open `exg_pod_lite_nrf52840.ino`.
3. Tools > Board > Seeed nRF52 Boards > **Seeed XIAO nRF52840** (or "... Sense" for a Sense board). Pick the port.
4. Upload. If the port is not found, press the XIAO's reset button twice quickly and try again.
5. Serial Monitor at 115200: one status line every second. Keys: e EEG, c ECG, m EMG, r RAW, n notch, s save.

## Safety

Wear the pod only on battery. Never connect USB while electrodes are on a person.
