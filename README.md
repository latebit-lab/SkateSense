# SkateSense

Skateboard data-collection device: an ESP32 + MPU6050 on the board records
2.5 s IMU windows around each trick, and you label them from your phone at
the skatepark. The result is a dataset for training a trick classifier in
[Edge Impulse](https://edgeimpulse.com).

- Plain C, ESP-IDF **v6.1** + FreeRTOS, target **ESP32 (ESP32-WROVER, 4 MB flash, 4 MB PSRAM)**
- MPU6050 at 200 Hz (DLPF 98 Hz, +-2000 dps, +-16 g), read from its FIFO on data-ready interrupts
- Phone web app (offline, embedded in the firmware) over a WebSocket: live chart, labelling, dataset, settings
- Dataset on LittleFS (`/data/dataset.bin`, binary records with CRC32), written with fsync before a label is acknowledged, so a slam that resets the board loses nothing
- Export as one JSON file, then convert it to Edge Impulse CSVs with `tools/export_to_edge_impulse.py`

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
                               wifi_app (APSTA, from voice-assistant, unchanged STA logic)
                                             ▲
                                        phone browser
```

All task stack sizes, priorities and core affinities are in
[`components/app_common/include/tasks_common.h`](components/app_common/include/tasks_common.h).

| Component | What it does |
|---|---|
| `components/imu` | MPU6050 driver (`driver/i2c_master.h`), `imu_task`, ring buffer, trigger, captures, calibration. Owns thresholds + calibration (NVS). |
| `components/recorder` | `recorder_task`, state machine, label catalog (`labels.c`), LittleFS JSONL store (`dataset_store.c`), PSRAM index. |
| `components/server` | Reused from voice-assistant: Wi-Fi (`wifi_app.c`) + HTTP server (`http_server.c`, OTA, Wi-Fi config). New: `skate_api.c` (WebSocket API, broadcaster, export, restart) and the web app in `webpage/`. |
| `components/flash_storage` | Reused as-is: NVS init + blob save/load. |
| `components/app_common` | `tasks_common.h` (task parameters, queue depths). |
| `main` | Wiring: queues, init/start order, mDNS (`skatesense.local`). |

## Hardware

### MPU6050 wiring (GY-521 breakout)

| GY-521 | ESP32-WROVER | Kconfig |
|---|---|---|
| VCC | 3V3 | |
| GND | GND | |
| SDA | GPIO 14 | `IMU_I2C_SDA_GPIO` |
| SCL | GPIO 25 | `IMU_I2C_SCL_GPIO` |
| INT | GPIO 4 | `IMU_INT_GPIO` (-1 = not wired, the FIFO is then polled every 50 ms) |
| AD0 | GND → address 0x68 (3V3 → 0x69, set `IMU_I2C_ADDRESS`) | |
| XDA, XCL | not connected | |

Change pins with `idf.py menuconfig` → *SkateSense IMU (MPU6050)*.
**Do not use GPIO 6-11** (SPI flash) or **GPIO 16/17** (PSRAM on WROVER); GPIO 34-39 are
input-only (fine for INT, not for SDA/SCL). The breakout already has 4.7 k pull-ups.

Also avoid the strapping pins 0, 2, 5, 12 and 15 for SDA/SCL: the breakout's
pull-ups would change the boot mode. GPIO12 in particular selects a 1.8 V flash
supply when high at reset, and the WROVER (3.3 V flash) then fails to boot.

Mount the sensor rigidly (e.g. under the deck between the trucks, or on the
truck baseplate) and always in the same orientation; recalibrate after
remounting. Power the ESP32 from a small USB power bank.

## Build and flash

```bash
. ~/esp/esp-idf/export.sh                      # same IDF v6.1 install + Python env Eclipse uses for build/
cd ~/eclipse-workspace/skate-sense
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor            # WROVER dev boards: CP210x/CH340 → /dev/ttyUSB*
```

The first build downloads `espressif/mdns`, `espressif/cjson` and
`joltwallet/littlefs` (versions pinned in `dependencies.lock`; do not run
`idf.py update-dependencies` casually). The boot log shows free internal RAM
and PSRAM, the dataset index and, once connected, the IP address.

### Flash layout (4 MB)

| Partition | Offset | Size | |
|---|---|---|---|
| nvs | 0x9000 | 20 KB | Wi-Fi credentials, IMU calibration + mount orientation, thresholds, label lists, next sample id |
| otadata | 0xe000 | 8 KB | |
| ota_0 / ota_1 | 0x10000 / 0x140000 | 1.19 MB each | app is ~984 KB (19 % headroom) |
| storage (LittleFS) | 0x270000 | 1.56 MB | dataset: ~6.1 KB per sample → **~250 samples**, then export + *Clear all* |

The dataset never goes to NVS. If you need more samples per session, drop OTA
(one 1.19 MB factory slot → about 190 more samples) or use a 8/16 MB module.

## At the skatepark

### One-time Wi-Fi setup (at home)

1. Power the board. Connect the phone to Wi-Fi **SkateSense-Setup** (password `skate1234`).
2. Open **http://192.168.111.1** → *Settings* → *Wi-Fi (phone hotspot)*.
3. Enter your phone's hotspot name and password → **Save** → **Restart to connect**.
   (iPhone: enable *Maximize Compatibility*, the ESP32 only does 2.4 GHz.)

### Session

1. Turn on the phone hotspot, power the board. It joins the hotspot (the IP is in the serial log).
2. Open **http://skatesense.local**. If your phone does not resolve `.local`, use the IP from
   the hotspot's connected-devices list. The SoftAP `SkateSense-Setup` / 192.168.111.1
   also keeps working as a fallback.
3. *Record* → *IMU calibration* → **Calibrate** with the board flat on the ground, wheels down, not moving.
4. *Record*: enter the rider name, set **Regular / Goofy** with the switch below it (remembered per rider), pick the obstacle and the trick, **Start session**. The banner turns green: **ARMED**.
5. Do the trick. When the trigger fires, the board keeps recording for 1.5 s, then the banner turns
   yellow (**CAPTURED**), the phone vibrates, and the label panel shows a preview of the window
   (dashed line = trigger).
6. Walk back at your own pace and tap **Clean / Sketchy / Fail / Bail**. The label uses the trick
   that is selected *at that moment*, so you can still correct the dropdown. **Skip** discards
   the capture, **Undo last** removes the last saved sample.
   - While a capture waits for a label, no new captures are taken (ARMED only).
   - Unlabelled captures are auto-skipped after 60 s (`RECORDER_AUTO_SKIP_S`, 0 = never).
   - If the phone loses Wi-Fi, the page reconnects by itself and shows the pending capture again.
7. Record plenty of **no_trick** samples too: hard pushes, kicking the board, stepping off,
   foot-braking. That class teaches the model not to call every jolt a trick.

### Phone and PC layouts

The same page has two layouts, chosen by the browser window width. Phones
get one column with big touch buttons (trigger thresholds and IMU calibration
at the end of Record). On a PC or tablet (window >= 1000 px wide) the tabs move
into the top bar, Record shows the label panel, session and tuning cards next
to the 3D view and a larger live chart, Dataset puts the storage summary and
the three label lists above a full-width sample table (with peak gyro/acc
columns), and Settings shows the device info next to Wi-Fi and firmware update. With a keyboard, on the Record tab:
**1-4** = quality buttons (in list order), **S** = skip, **U** = undo last.

### 3D board view

The *3D board* card on the Record tab draws the board from the IMU data: live
(orientation from gyro + gravity, 25 Hz) and, while a capture waits for a
label, a looping replay of it (100 Hz, 0.5x / 0.25x / 1x, yellow mark =
trigger). It is drawn by the browser on a plain canvas; the ESP32 only serves
`board3d.js` (~15 KB of flash). There is no compass, so the heading drifts:
**Reset** (or double click) turns the nose back to the right; drag to orbit.
For correct motion, calibrate first (up axis) and pick the sensor axis that
points to the nose in *Record → IMU calibration*. **Hide** stops drawing.

### Labels

*Dataset → Labels* edits three lists at runtime (stored in NVS):

- **tricks**, the Edge Impulse classes. Riding variants go into the name, e.g. `fakie_kickflip`
  (the rider's stance, regular/goofy, is not a label list but the switch in the Session card);
- **landing qualities** (quality buttons, keys 1-4);
- **obstacles**: only `flat` at first; add your own (`pyramid`, `quarter`, `curb`, ...).
  The obstacle is chosen in the Session card and stored with every sample.

The labels are tiles: **drag a tile to change the order** (on a phone, hold a
tile briefly, then drag). The order is used by the trick dropdown and the
quality buttons. The initial lists come from `RECORDER_DEFAULT_TRICKS` /
`_QUALITIES` / `_OBSTACLES` in menuconfig. Names are `[a-z0-9_]`, max 23
characters. Removing a label never changes samples already recorded with it.

### Trigger thresholds

Defaults: |gyro| > **500 dps** or | |acc| - 1 g | > **4.0 g**, held for at
least **20 ms** (4 consecutive samples), 1.5 s refractory. The minimum duration
filters out short vibration spikes from riding on rough ground, while pops and
flips stay above the threshold much longer. The capture window is aligned to
the start of the motion. Adjust all three in *Record → Trigger thresholds* (saved in NVS): if
riding or handling the board starts captures, raise them; if small ollies
are missed, lower the gyro threshold first.

## Export → Edge Impulse

1. *Dataset* → **Export dataset (JSON)** downloads `skatesense-dataset.json`:

   ```json
   { "version": 1, "fw": "0.1.0", "sample_rate_hz": 200,
     "axes": ["accX","accY","accZ","gyrX","gyrY","gyrZ"],
     "acc_scale_to_ms2": 0.00478840332031, "gyro_scale_to_dps": 0.0609756097561,
     "acc_range_g": 16, "gyro_range_dps": 2000,
     "window": {"pre_samples": 200, "post_samples": 300},
     "calibration": {"offsets_applied": true, "valid": true, "mount": "+Z", ...},
     "labels": {"trick": [...], "quality": [...]},
     "samples": [ { "id": 12, "trick": "kickflip", "quality": "clean", "rider": "Ann", "stance": "regular", "obstacle": "flat",
                    "t_unix_ms": 1732380000000, "trigger_index": 200, "uptime_ms": 123456,
                    "peak_gyro_dps": 812.3, "peak_acc_g": 5.12, "trigger": "gyro", "n": 500,
                    "data": [[ax,ay,az,gx,gy,gz], ...500 rows of raw int16...] } ] }
   ```

   `data` holds raw int16 sensor units with the calibration offsets already subtracted;
   multiply by the scale factors to get m/s² and deg/s. `t_unix_ms` comes from the phone's
   clock at session start.

2. Convert (Python 3, standard library only):

   ```bash
   python3 tools/export_to_edge_impulse.py skatesense-dataset.json --out ei_csv
   # default --qualities clean,sketchy ; add fail,bail for a later "landed?" model:
   python3 tools/export_to_edge_impulse.py skatesense-dataset.json --qualities clean,sketchy,fail,bail --out ei_all
   ```

   Filter by obstacle with `--obstacles flat` (samples recorded before obstacles existed count as `flat`).
   Stance (samples without it count as `regular`): by default the label is just the trick and the stance
   is metadata; `--stance-label` makes `kickflip_goofy` / `kickflip_regular` classes; `--mirror-goofy`
   mirrors goofy samples into regular ones so both stances train one class (needs a calibrated device and
   `--nose-axis x|y|z`, the sensor axis along the board); `--stances goofy` exports one stance only.
   This writes `ei_csv/<trick>.<id>.csv` (`timestamp` in ms, `accX..accZ` in m/s², `gyrX..gyrZ` in dps),
   plus `samples.csv` (metadata table) and `info.labels` (uploader manifest with quality/rider as metadata).

3. Upload:
   - **CLI** (`npm install -g edge-impulse-cli`):
     ```bash
     edge-impulse-uploader --category split ei_csv/*.csv          # label = file name prefix
     # or, keeping quality/rider as sample metadata:
     edge-impulse-uploader --info-file ei_csv/info.labels
     ```
   - **Studio**: *Data acquisition → Upload data*, select the CSV files, *Label: infer from filename*,
     *Automatically split between training and testing*.
   The first CSV upload may ask you to configure the **CSV Wizard**: timestamp column `timestamp`
   (milliseconds), value columns `accX…gyrZ`, one sample per file.

4. Impulse suggestion: window 2500 ms (or ~1500 ms with a stride, to stay
   centred on the trigger at 1.0 s), 200 Hz, *Spectral analysis* or raw data, classification block.

## Development without hardware

`tools/mock_device.py` serves the web app and fakes the device's WebSocket
protocol (synthetic live data, a fake trick every 6 s while ARMED):

```bash
pip install "websockets>=10,<14"
python3 tools/mock_device.py --port 8080 --pending    # http://localhost:8080/
```

## Storage details

`/data/dataset.bin`: an append-only sequence of binary records (format in
[`components/recorder/dataset_store.h`](components/recorder/dataset_store.h)):

```
header 20 B   magic "SSK1", type (1 = sample, 2 = tombstone), version, meta_len, id, data_len, CRC32
meta          {"id":12,"trick":"kickflip","quality":"clean","rider":"Ann","stance":"regular","obstacle":"flat","t_unix_ms":...,
               "trigger_index":200,"uptime_ms":...,"peak_gyro_dps":812.3,"peak_acc_g":5.12,"trigger":"gyro","n":500}
data          500 x 6 int16 little-endian (ax ay az gx gy gz) = 6000 B
```

One sample is ~6.05 KB (the JSON-array form would be ~20 KB; flash is the scarce resource).
The export turns the records back into the JSON document above.

- **Undo** of the last sample truncates the file (that record is always at the end).
- **Delete** of any other sample appends a tombstone record; dead records are removed
  on the next boot or with *Dataset → Compact storage*, provided there is room for the copy
  (otherwise export + *Clear all*).
- At boot every record is verified (CRC32). A damaged record is skipped, the scan resynchronises on
  the next valid record after corrupt bytes, and a torn tail (power lost mid-write) is cut off.
- Sample ids are not reused while the dataset exists (counter in NVS, cross-checked against the file
  at boot). **Clear all resets the counter to 1**, so the next export again produces `ollie.1.csv`, ...:
  upload each export to Edge Impulse separately (or rename/prefix the files) so names do not collide.
- Firmware 0.1.0 stored base64 text in `/data/dataset.jsonl`. It is converted automatically at the
  first boot of a newer firmware (the old file is deleted only after a complete conversion; if the
  partition is too full for the copy, recording stays disabled and the old file is kept).

## WebSocket protocol

See [`components/server/skate_api.h`](components/server/skate_api.h). Browser → device:
`{"cmd":"session_start","rider":"Ann","stance":"regular","trick":"ollie","obstacle":"flat","unix_ms":...}`, `label {quality}`, `skip`,
`undo`, `delete {id}`, `select_trick`, `set_thresholds`, `calibrate`, `label_add/remove/reorder/reset`, …
Device → browser: `hello`, `state` (every change + 2 s heartbeat), `live`, `capture`, `samples`,
`info`, `labels`, `error`.
