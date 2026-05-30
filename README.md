# Antenna Test Firmware

A known-good BLE peripheral for the [Antenna](https://antennakit.dev) CoreBluetooth
kit. Flash it to an ESP32-S3 and you get a device you can scan, connect to, read
from, write to, subscribe to, and push firmware blobs at — every public Antenna
API has a characteristic here that exercises it.

> v1 receives and CRC-verifies OTA images but does **not** flash itself with them.
> That is enough to validate `OTAUpdater` end-to-end (chunk fidelity + CRC32).

## Hardware

- **Board:** ESP32-S3-WROOM-1 (N16R8 recommended; N8/N16 fine). Plain ESP32 also builds.
- **Cable:** USB-C that carries data (not charge-only).

## Build & flash

Requires [ESP-IDF v5.3+](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/get-started/).

```bash
. ~/esp-idf/export.sh
idf.py set-target esp32s3
idf.py -p /dev/cu.usbmodem* flash monitor
```

Successful boot logs:

```
I (xxxx) ANTENNA: NimBLE host task started
I (xxxx) ANTENNA: Advertising as 'Antenna Test'
```

The device advertises as **Antenna Test**. Open the Antenna DemoApp, scan, connect.

## GATT service tree

Custom service `8EC90000-F315-4F60-9FB8-838830DAEA50`:

| Characteristic | UUID suffix | Properties | Purpose |
|----------------|-------------|-----------|---------|
| Counter | `...0001` | read | uint32 LE, +1 every 1 s while connected |
| Echo | `...0002` | read / write / write-no-rsp | stores and returns up to 244 bytes |
| Notify Timer | `...0003` | read / notify | uint32 LE tick, pushed every interval |
| Config | `...0004` | read / write / notify | uint16 LE notify interval (100–10000 ms) |
| OTA Data | `...0005` | write-no-rsp | firmware bytes, MTU-sized chunks |
| OTA Control | `...0006` | write / notify | start / commit / abort + result codes |

Plus the standard Device Information Service (`0x180A`) exposing Manufacturer
(`Antenna Kit`) and Firmware Revision (`0.1.0`).

## OTA wire protocol

| Frame | Bytes | Result notification |
|-------|-------|---------------------|
| Start | `[0x01][u32 size LE][u32 crc LE]` | `[0x81,0x00]` ready / `[0x81,err]` |
| Data | raw bytes on OTA Data | (none) |
| Commit | `[0x02][u32 crc LE]` | `[0x82,0x00]` ok / `0x01` CRC / `0x02` size / `0x03` overrun |
| Abort | `[0x03]` | (none) |

CRC32 is IEEE 802.3 / zlib (init `0xFFFFFFFF`, poly `0xEDB88320`, final XOR),
byte-for-byte identical to `Antenna.OTAUpdater.crc32`.

## License

MIT — see [LICENSE](LICENSE). Reuse freely.
