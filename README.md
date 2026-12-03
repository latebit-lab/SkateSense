<div align="center">

# SkateSense

**An open-source IMU data logger for skateboard trick recognition.**

Stick an ESP32 and an MPU6050 under your deck, label tricks from your phone at the
skatepark, and export a clean dataset for training a trick classifier.

[![License: Apache 2.0](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](LICENSE)
[![ESP-IDF v6.1](https://img.shields.io/badge/ESP--IDF-v6.1-red.svg)](https://docs.espressif.com/projects/esp-idf/)
[![Target: ESP32](https://img.shields.io/badge/target-ESP32--WROVER-green.svg)](#hardware)
[![Edge Impulse](https://img.shields.io/badge/export-Edge%20Impulse-6f42c1.svg)](#exporting-to-edge-impulse)

</div>

---

## Table of contents

- [Overview](#overview)
- [Features](#features)
- [Hardware](#hardware)
- [Getting started](#getting-started)
- [Usage](#usage)
- [Exporting to Edge Impulse](#exporting-to-edge-impulse)
- [Architecture](#architecture)
- [Storage format](#storage-format)
- [WebSocket protocol](#websocket-protocol)
- [Project structure](#project-structure)
- [Contributing](#contributing)
- [License](#license)

## Overview

SkateSense records a 2.5 s window of accelerometer and gyroscope data around every
trick. The device detects the pop on its own, you tap a label (*clean / sketchy / fail /
bail*) on your phone, and the sample is saved to flash. After a session you export the
whole dataset as one JSON file and convert it to CSVs ready for
[Edge Impulse](https://edgeimpulse.com) or your own training pipeline.

Everything runs on the board: the firmware hosts an offline web app over Wi-Fi, so
all you need at the skatepark is a phone hotspot and a USB power bank.

## Features

- **200 Hz, 6-axis IMU capture:** MPU6050 at ±16 g / ±2000 dps (DLPF 98 Hz), read from its
  FIFO on data-ready interrupts.
- **Automatic trigger:** gyro or acceleration threshold with a minimum duration and a
  refractory period. Each capture holds 1.0 s before and 1.5 s after the trigger (500 samples).
- **Phone web app:** live chart, 3D board view, capture preview with trimming,
  labelling, dataset browser and settings. Served by the device, works offline.
- **Slam-proof storage:** binary records with CRC32 on LittleFS, fsynced before a label is
  acknowledged, so a crash that resets the board loses nothing.
- **Configurable labels:** trick, landing quality and obstacle lists, editable at runtime,
  plus rider name and stance (regular / goofy) for every sample.
- **Calibration:** gyro and accelerometer offsets and the mounting orientation are stored
  in NVS.
- **Export:** one JSON file, plus a converter script that writes Edge Impulse CSVs. It can
  filter by quality, obstacle and stance, and mirror goofy samples into regular ones.
- **OTA updates** and Wi-Fi setup from the browser, with mDNS (`skatesense.local`).

## Hardware

| Part | Notes |
|---|---|
| ESP32-WROVER module or dev board | 4 MB flash, 4 MB PSRAM (PSRAM is required on the classic ESP32) |
| *or* an ESP32-C3 board with an on-board MPU6050 | 4 MB flash, no PSRAM needed, sensor already wired (see below) |
| MPU6050 breakout (GY-521) | 4.7 kΩ I²C pull-ups are already on the board |
| USB power bank | Small enough to mount on the deck |
| Mounting | Rigid, e.g. under the deck between the trucks or on a baseplate |

### Wiring

| GY-521 | ESP32 | Kconfig option |
|---|---|---|
| VCC | 3V3 | |
| GND | GND | |
| SDA | GPIO 26 | `IMU_I2C_SDA_GPIO` |
| SCL | GPIO 27 | `IMU_I2C_SCL_GPIO` |
| INT | GPIO 14 | `IMU_INT_GPIO` (`-1` = not wired, the FIFO is then polled every 50 ms) |
| AD0 | GND → address `0x68` | 3V3 → `0x69`, set `IMU_I2C_ADDRESS` |
| XDA, XCL | not connected | |

Change the pins with `idf.py menuconfig` → *SkateSense IMU (MPU6050)*.

> [!WARNING]
> - Do not use GPIO 6–11 (SPI flash) or GPIO 16/17 (PSRAM on WROVER).
> - GPIO 34–39 are input-only: fine for INT, not for SDA/SCL.
> - Avoid the strapping pins 0, 2, 5, 12 and 15 for SDA/SCL. The breakout's pull-ups would
>   change the boot mode. GPIO 12 high at reset selects a 1.8 V flash supply, and the
>   WROVER (3.3 V flash) then fails to boot.

### ESP32-C3 board with an on-board MPU6050

The project also builds for an ESP32-C3 board that carries the MPU6050, a CH340 USB-UART
and a GND/BOOT jumper. The sensor is wired on the board, and these are the Kconfig
defaults for `esp32c3`:

| MPU6050 | ESP32-C3 |
|---|---|
| SDA | GPIO 2 |
| SCL | GPIO 3 |
| INT | GPIO 4 |
| Address | `0x68` |

```bash
idf.py set-target esp32c3
idf.py build
idf.py -p /dev/ttyUSB0 --before no-reset flash monitor
```

The board has no auto-reset circuit. To flash it, close the GND/BOOT jumper and replug USB.
To run the firmware, open the jumper and replug USB again. On the single-core C3, `imu_task`
shares core 0 with Wi-Fi, and the large buffers come from internal RAM.

Always mount the sensor in the same orientation, and recalibrate after remounting.

## Getting started

### Prerequisites

- [ESP-IDF **v6.1**](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/get-started/)
- Python 3 (for the export tool, standard library only)

### Build and flash

```bash
git clone https://github.com/latebit-lab/SkateSense.git
cd SkateSense
. $HOME/esp/esp-idf/export.sh
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

The first build downloads `espressif/mdns`, `espressif/cjson` and `joltwallet/littlefs`.
Their versions are pinned in `dependencies.lock`, so avoid running
`idf.py update-dependencies` without a reason. The boot log shows free internal RAM and
PSRAM, the dataset index and, once connected, the IP address.

### Flash layout (4 MB)

| Partition | Offset | Size | Contents |
|---|---|---|---|
| `nvs` | `0x9000` | 20 KB | Wi-Fi credentials, calibration, thresholds, label lists, next sample id |
| `otadata` | `0xe000` | 8 KB | |
| `ota_0` / `ota_1` | `0x10000` / `0x140000` | 1.19 MB each | Application (~984 KB, 19 % headroom) |
| `storage` (LittleFS) | `0x270000` | 1.56 MB | Dataset: ~6.1 KB per sample → **~250 samples** |

The dataset never goes to NVS. For more samples per session, drop OTA (one 1.19 MB factory
slot gives room for about 190 more samples) or use an 8/16 MB module.

### First-time Wi-Fi setup

1. Power the board and connect your phone to the Wi-Fi network **SkateSense-Setup**
   (password `skate1234`).
2. Open **http://192.168.111.1** → *Settings* → *Wi-Fi (phone hotspot)*.
3. Enter your phone hotspot's name and password, tap **Save**, then **Restart to connect**.

> [!NOTE]
> On an iPhone, enable *Maximize Compatibility* in the hotspot settings: the ESP32 only
> supports 2.4 GHz.

## Usage

### Recording a session

1. Turn on the phone hotspot and power the board. It joins the hotspot.
2. Open **http://skatesense.local**. If your phone does not resolve `.local` names, use the
   IP from the hotspot's connected-devices list. The `SkateSense-Setup` access point
   (192.168.111.1) also stays available as a fallback.
3. *Record* → *IMU calibration* → **Calibrate**, with the board flat on the ground, wheels
   down and not moving.
4. Enter the rider name and set **Regular / Goofy** (remembered per rider). Pick the
   obstacle and the trick, then tap **Start session**. The banner turns green: **ARMED**.
5. Do the trick. When the trigger fires, the board keeps recording for 1.5 s. The banner then
   turns yellow (**CAPTURED**), the phone vibrates, and the label panel shows a preview of
   the window (the dashed line marks the trigger).
6. Walk back and tap **Clean / Sketchy / Fail / Bail**. The label uses the trick that is
   selected *at that moment*, so you can still fix the dropdown first. **Skip** discards
   the capture, **Undo last** removes the last saved sample.

While a capture is waiting for a label, no new captures are taken. Unlabelled captures are
skipped automatically after 60 s (`RECORDER_AUTO_SKIP_S`, `0` = never). If the phone loses
Wi-Fi, the page reconnects by itself and shows the pending capture again.

> [!TIP]
> Record plenty of **`no_trick`** samples too: hard pushes, kicking the board, stepping off,
> foot-braking. That class teaches the model not to call every jolt a trick.

### Phone and desktop layouts

The web app picks its layout from the window width. Phones get a single column with large
touch buttons. On a desktop or tablet (≥ 1000 px), the tabs move into the top bar and
the cards are laid out side by side. Keyboard shortcuts on the *Record* tab:

| Key | Action |
|---|---|
| `1`–`4` | Quality buttons (in list order) |
| `S` | Skip |
| `U` | Undo last |

### 3D board view

The *3D board* card on the *Record* tab draws the board from IMU data: live (orientation from
gyro and gravity, 25 Hz) and, while a capture is waiting for a label, as a looping replay at
0.25×, 0.5× or 1× (a yellow mark shows the trigger). Rendering happens in the browser on a
plain canvas; the ESP32 only serves `board3d.js` (~15 KB of flash).

There is no magnetometer, so the heading drifts. **Reset** (or double-click) turns the nose
back to the right, and dragging orbits the view. For correct motion, calibrate first and
choose the sensor axis that points to the nose in *Record → IMU calibration*.

### Labels

*Dataset → Labels* edits three lists at runtime (stored in NVS):

- **Tricks** are the classifier classes. Riding variants go into the name, e.g.
  `fakie_kickflip`. Stance (regular / goofy) is not a label but a switch in the session card.
- **Landing qualities** map to the quality buttons and keys `1`–`4`.
- **Obstacles** start with `flat`. Add your own (`pyramid`, `quarter`, `curb`, …).

Drag a tile to reorder (on a phone, press and hold first). Names use `[a-z0-9_]` and are at
most 23 characters long. The defaults come from `RECORDER_DEFAULT_TRICKS`, `_QUALITIES` and
`_OBSTACLES` in menuconfig. Removing a label never changes samples already recorded with it.

### Trigger thresholds

| Parameter | Default |
|---|---|
| Gyro magnitude | > 500 dps |
| Acceleration deviation (\|\|acc\| − 1 g\|) | > 4.0 g |
| Minimum duration | 20 ms (4 consecutive samples) |
| Refractory period | 1.5 s |

The minimum duration filters out short vibration spikes from rough ground, while pops and
flips stay above the threshold much longer. The capture window is aligned to the start of
the motion. Tune the thresholds in *Record → Trigger thresholds* (saved in NVS). If riding
or handling the board starts captures, raise them. If small ollies are missed, lower the
gyro threshold first.

## Exporting to Edge Impulse

### 1. Export the dataset

*Dataset* → **Export dataset (JSON)** downloads `skatesense-dataset.json`:

```json
{
  "version": 1, "fw": "0.3.0", "sample_rate_hz": 200,
  "axes": ["accX", "accY", "accZ", "gyrX", "gyrY", "gyrZ"],
  "acc_scale_to_ms2": 0.00478840332031, "gyro_scale_to_dps": 0.0609756097561,
  "acc_range_g": 16, "gyro_range_dps": 2000,
  "window": { "pre_samples": 200, "post_samples": 300 },
  "calibration": { "offsets_applied": true, "valid": true, "mount": "+Z", "...": "..." },
  "labels": { "trick": ["..."], "quality": ["..."], "obstacle": ["..."] },
  "samples": [{
    "id": 12, "trick": "kickflip", "quality": "clean", "rider": "Ann",
    "stance": "regular", "obstacle": "flat",
    "t_unix_ms": 1732380000000, "trigger_index": 200, "uptime_ms": 123456,
    "peak_gyro_dps": 812.3, "peak_acc_g": 5.12, "trigger": "gyro", "n": 500,
    "data": [[0, 0, 0, 0, 0, 0], "... 500 rows of raw int16 ..."]
  }]
}
```

`data` holds raw int16 sensor units with the calibration offsets already subtracted.
Multiply by the scale factors to get m/s² and °/s. `t_unix_ms` comes from the phone's clock
at session start.

### 2. Convert to CSV

```bash
python3 tools/export_to_edge_impulse.py skatesense-dataset.json --out ei_csv

# include failed landings too, e.g. for a "landed?" model
python3 tools/export_to_edge_impulse.py skatesense-dataset.json \
    --qualities clean,sketchy,fail,bail --out ei_all
```

| Option | Effect |
|---|---|
| `--qualities` | Qualities to export (default `clean,sketchy`) |
| `--obstacles flat` | Filter by obstacle (older samples without one count as `flat`) |
| `--stances goofy` | Export one stance only (samples without one count as `regular`) |
| `--stance-label` | Use `kickflip_goofy` / `kickflip_regular` as classes |
| `--mirror-goofy --nose-axis x\|y\|z` | Mirror goofy samples into regular ones (needs a calibrated device) |

The script writes `ei_csv/<trick>.<id>.csv` (`timestamp` in ms, `accX..accZ` in m/s²,
`gyrX..gyrZ` in °/s), a `samples.csv` metadata table and an `info.labels` uploader manifest
with quality and rider as metadata.

### 3. Upload

With the [Edge Impulse CLI](https://docs.edgeimpulse.com/docs/tools/edge-impulse-cli)
(`npm install -g edge-impulse-cli`):

```bash
edge-impulse-uploader --category split ei_csv/*.csv     # label = file name prefix
edge-impulse-uploader --info-file ei_csv/info.labels    # keeps quality/rider as metadata
```

Or in Studio: *Data acquisition → Upload data*, select the CSVs, *Label: infer from
filename*, *Automatically split between training and testing*. The first CSV upload may ask
you to configure the CSV Wizard: timestamp column `timestamp` (milliseconds), value columns
`accX` … `gyrZ`, one sample per file.

**Suggested impulse:** a 2500 ms window (or ~1500 ms with a stride, to stay centred on the
trigger at 1.0 s), 200 Hz, *Spectral analysis* or raw data, and a classification block.

## Architecture

```
                 core 1                                    core 0
 MPU6050 ──INT──► imu_task (prio 12)
  (I2C 400k,      │ FIFO drain, offsets, 3 s ring (600 samples, internal RAM)
   FIFO)          │ trigger: |gyro| > thr  OR  ||acc|-1g| > thr, 1.5 s refractory
                  │ on trigger (only when ARMED): +1.5 s, copy 1.0 s pre + 1.5 s post
                  │ = 500 samples into a PSRAM capture_t
                  │
                  ├──(capture queue: capture_t*)──────────► recorder_task (prio 6)
                  │                                          │ owns the dataset + label catalog
                  │                                          │ IDLE → ARMED → PENDING_LABEL → ARMED
                  │                                          │ /data/dataset.bin (LittleFS) + PSRAM index
                  │                                          │ NVS: id counter (via flash_storage)
                  │                     (cmd queue) ────────►│
                  │                          ▲               │(events: state / capture / dataset / labels)
                  │                          │               ▼
                  └──(live queue, every 8th ─┼───────► ws_bcast task (prio 4)
                      sample = 25 Hz,        │          batches live data, pushes state + capture
                      dropped if full)       │          preview to every WebSocket client
                                             │               │
                               HTTP server (httpd, prio 4)   │
                               /ws handler: parse JSON  ─────┘ (sends via httpd_ws_send_data)
                               commands → recorder_post(), reads → thread-safe recorder API
                               /api/export, /api/OTA/*, /api/config/network, /api/system/restart
                                             ▲
                                   wifi_app (AP + STA)
                                             ▲
                                        phone browser
```

All task stack sizes, priorities and core affinities live in
[`components/app_common/include/tasks_common.h`](components/app_common/include/tasks_common.h).

## Storage format

`/data/dataset.bin` is an append-only sequence of binary records (format in
[`components/recorder/dataset_store.h`](components/recorder/dataset_store.h)):

```
header 20 B   magic "SSK1", type (1 = sample, 2 = tombstone), version, meta_len, id, data_len, CRC32
meta          {"id":12,"trick":"kickflip","quality":"clean","rider":"Ann","stance":"regular","obstacle":"flat",
               "t_unix_ms":...,"trigger_index":200,"uptime_ms":...,"peak_gyro_dps":812.3,"peak_acc_g":5.12,
               "trigger":"gyro","n":500}
data          500 x 6 int16 little-endian (ax ay az gx gy gz) = 6000 B
```

One sample takes ~6.05 KB (a JSON array would take ~20 KB, and flash is the scarce resource).
The export turns the records back into the JSON document above.

<details>
<summary>Deletion, recovery and sample ids</summary>

- **Undo** of the last sample truncates the file (that record is always at the end).
- **Delete** of any other sample appends a tombstone. Dead records are removed at the next
  boot or with *Dataset → Compact storage*, if there is room for the copy (otherwise export
  and *Clear all*).
- At boot every record is verified with CRC32. A damaged record is skipped, the scan
  resynchronises on the next valid record, and a torn tail (power lost mid-write) is cut off.
- Sample ids are never reused while the dataset exists (the counter in NVS is cross-checked
  against the file at boot). **Clear all resets the counter to 1**, so the next export again
  produces `ollie.1.csv`, …: upload each export to Edge Impulse separately, or rename the
  files, so that names do not collide.
- Firmware 0.1.0 stored base64 text in `/data/dataset.jsonl`. Newer firmware converts it
  automatically at the first boot. The old file is deleted only after a complete conversion.
  If the partition is too full for the copy, recording stays disabled and the old file is kept.

</details>

## WebSocket protocol

The web app talks to the device over a single WebSocket at `/ws`. See
[`components/server/skate_api.h`](components/server/skate_api.h) for the full list.

| Direction | Messages |
|---|---|
| Browser → device | `session_start {rider, stance, trick, obstacle, unix_ms}`, `label {quality}`, `skip`, `undo`, `delete {id}`, `select_trick`, `set_thresholds`, `calibrate`, `label_add` / `label_remove` / `label_reorder` / `label_reset`, … |
| Device → browser | `hello`, `state` (on every change + 2 s heartbeat), `live`, `capture`, `samples`, `info`, `labels`, `error` |

## Project structure

```
├── main/                     Wiring: queues, init/start order, mDNS
├── components/
│   ├── imu/                  MPU6050 driver, imu_task, ring buffer, trigger, captures, calibration
│   ├── recorder/             recorder_task, state machine, label catalog, LittleFS store, PSRAM index
│   ├── server/               Wi-Fi, HTTP server, OTA, WebSocket API, export
│   │   └── webpage/          The phone web app (HTML/JS/CSS embedded in the firmware)
│   ├── flash_storage/        NVS init + blob save/load
│   └── app_common/           Task parameters and queue depths
├── tools/
│   └── export_to_edge_impulse.py
└── partitions.csv
```

## Contributing

Contributions are welcome! Bug reports, new trick datasets, firmware improvements and
model experiments are all useful.

1. Fork the repository and create a branch from `master`.
2. Keep changes focused, and follow the existing code style (`.clang-format` is in the repo root).
3. Make sure `idf.py build` passes, and test on hardware where you can.
4. Open a pull request describing what you changed and why.

For larger changes, please open an issue first to discuss the idea.

## License

SkateSense is licensed under the [Apache License 2.0](LICENSE).
