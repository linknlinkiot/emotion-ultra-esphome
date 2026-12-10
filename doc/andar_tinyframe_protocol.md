# ANDAR TinyFrame Interface Protocol (Human Detection 2D/3D)

Technical reference for the **ANDAR TinyFrame** binary communication protocol used by the 60 GHz mmWave radar module (`human_detection_2D/3D`, V3.2.0 / Rev 2.1), along with firmware-specific extensions used in this repository.

---

## 1. Transport & Frame Format

### 1.1 Serial / SPI Parameters

- **UART2 (Control, Configuration, Targets, Presence, OTA)**:
  - Baud rate: `115200 bps` (unless otherwise specified)
  - Format: `8N1` (8 data bits, no parity, 1 stop bit), no hardware flow control
- **SPI2 Slave (Optional Point-Cloud Streaming)**:
  - Uses the exact same TinyFrame binary framing over unidirectional SPI (`MOSI` / `CLK` / `CS`) for high-rate `0x0A08` point-cloud frames.

### 1.2 Frame Structure

Each TinyFrame packet consists of an 8-byte header, a variable-length payload (`DATA`), and a trailing payload checksum (present only when `LEN > 0`):

| Field | Size | Type | Endianness | Description |
|---|---:|---|---|---|
| `SOF` | 1 byte | `uint8` | — | Start of frame, fixed `0x01` |
| `ID` | 2 bytes | `uint16` | Big-Endian | Frame sequence ID (`0`–`65535`); MSB acts as peer bit (`1` vs `0`) to avoid collisions, and may be echoed in responses |
| `LEN` | 2 bytes | `uint16` | Big-Endian | Payload length `N` in bytes (UART max `1024` bytes per spec; SPI parser supports up to `2048` bytes) |
| `TYPE` | 2 bytes | `uint16` | Big-Endian | Message type identifier |
| `HEAD_CKSUM` | 1 byte | `uint8` | — | Header checksum: bitwise NOT of XOR of the first 7 bytes (`SOF` through `TYPE`) |
| `DATA` | `N` bytes | — | **Little-Endian** | Payload bytes (`N = LEN`); omitted when `LEN == 0` |
| `DATA_CKSUM` | 1 byte | `uint8` | — | Payload checksum: bitwise NOT of XOR of all `N` bytes of `DATA`; omitted when `LEN == 0` |

### 1.3 Endianness & Checksum Rules

- **Header & Checksums**: `SOF`..`HEAD_CKSUM` (including `ID`, `LEN`, `TYPE`) are **Big-Endian**.
- **Payload (`DATA`)**: Multi-byte integers and IEEE-754 floats inside `DATA` are **Little-Endian**.
  - Example (`uint32` `0x12345678`): transmitted on the wire as `0x78 0x56 0x34 0x12`.
  - Example (`float` `20.3f`): wire bytes `0x66 0x66 0xA2 0x41` assemble to `0x41A26666` (`20.3f`).
- **Checksum Algorithm (`TF_CKSUM_XOR`)**:

```c
uint8_t tf_checksum(const uint8_t *data, size_t len) {
    uint8_t ret = 0;
    for (size_t i = 0; i < len; i++) {
        ret ^= data[i];
    }
    return (uint8_t)(~ret);
}
```

### 1.4 Operational Notes

1. **Command Acknowledgement**: When the host sends a configuration/command TF frame, the radar first echoes a frame with the same `TYPE` and `LEN = 0` (no `DATA` and no `DATA_CKSUM`) to acknowledge receipt. If no ACK is received, resend the command.
2. **Low-Power Sleep & Wake-Up**: When unoccupied low-power mode is enabled, the radar enters sleep mode when no presence is detected. Before sending configuration commands, wake the radar by pulling its UART RX pin low or sending a configuration command and reading back the setting to confirm; resend if no reply arrives.
3. **Active Window**: After receiving host data or waking up, the radar remains in normal working mode for at least `10 s` before returning to unoccupied low-power sleep.

---

## 2. Message Types Overview

### Host → Radar Commands

| `TYPE` | Name | Payload Size | Description |
|---|---|---:|---|
| `0x0201` | Control Command | 4 bytes | Execute control/query action (`int32 command`) |
| `0x0202` | Set Area (2D / 3D) | 20 B (2D) / 28 B (3D) | Configure noise or detection bounding box (`area_id` + bounds) |
| `0x0203` | Set Hold Delay | 4 bytes | Set occupancy absence hold time in seconds |
| `0x0204` | Set Z-Axis Range (3D) | 8 bytes | Set `z_min`, `z_max` working bounds in meters |
| `0x0205` | Set Low-Power Sleep Time | 4 bytes | Set unoccupied low-power sleep interval in ms |
| `0x0207` | Set Output Interval *(fw ext)* | 4 bytes | Set output interval (`uint32`, e.g. `1`) before enabling point cloud |
| `0x3000` | Enter Bootloader *(fw ext)* | 0 bytes | Switch radar to XMODEM-CRC16 bootloader for firmware update |
| `0xFFFF` | Query Firmware Version *(fw ext)* | 0 bytes | Request 4-byte firmware version (`project, major, minor, patch`) |

### Radar → Host Reports & Responses

| `TYPE` | Name | Payload Size | Description |
|---|---|---:|---|
| `0x0100` | Startup Version Banner *(fw ext)* | Variable (string) | ASCII version string emitted at boot (e.g., `"3.18.3"`) |
| `0x0A04` | Human Target Coordinates | `4 + N × 20` B *(or `4 + N × 16` B)* | Tracked target list (`target_num` + target entries) |
| `0x0A08` | Point-Cloud Coordinates | `4 + N × 20` B (3D) / `4 + N × 16` B (2D) | Raw radar point cloud (streamed over SPI when enabled) |
| `0x0A0A` | Zone Occupancy Status | 16 bytes | Presence state (`0`/`1`) for 4 detection zones |
| `0x0A0B` | Report Noise Areas | `4 × 16` B (2D) / `4 × 24` B (3D) | 4 configured interference/noise areas (reply to `0x0201` cmd `0x02`) |
| `0x0A0C` | Report Detection Areas | `4 × 16` B (2D) / `4 × 24` B (3D) | 4 configured detection areas (reply to `0x0201` cmd `0x02`) |
| `0x0A0D` | Report Hold Delay | 4 bytes | Current absence hold time in seconds |
| `0x0A0E` | Report Sensitivity | 1 byte | `0`: Low, `1`: Medium, `2`: High |
| `0x0A0F` | Report Trigger Speed | 1 byte | `0`: Slow, `1`: Medium, `2`: Fast |
| `0x0A10` | Report Z-Axis Range (3D) | 8 bytes | Current `[z_min, z_max]` in meters |
| `0x0A11` | Report Install Mode (3D) | 1 byte | `0`: Ceiling (top), `1`: Wall (side) |
| `0x0A12` | Report Low-Power Mode | 1 or 4 bytes | `0`: Disabled, `1`: Enabled |
| `0x0A13` | Report Low-Power Sleep Time | 4 bytes | Current sleep time in ms |
| `0x0A14` | Report Working Mode | 1 byte | `0`: Unoccupied low-power mode, `1`: Normal mode |
| `0xFFFF` | Report Firmware Version *(fw ext)* | 4 bytes | `uint8 project, major, minor, patch` |

---

## 3. Detailed Message Specifications

### 3.1 `0x0201` — Control Command (Host → Radar)

Payload: `int32 command` (`LEN = 4`).

| Command | Action | Notes |
|---|---|---|
| `0x01` | Auto-generate noise area | — |
| `0x02` | Get noise and detection areas | Radar replies with `0x0A0B` and `0x0A0C` |
| `0x03` | Clear noise areas | — |
| `0x04` | Reset detection areas | — |
| `0x05` | Get hold delay time | Radar replies with `0x0A0D` |
| `0x06` | Enable point-cloud output (`0x0A08`) | Used with `0x0207` for SPI point-cloud streaming |
| `0x07` | Disable point-cloud output | — |
| `0x08` | Enable target output (`0x0A04`) | — |
| `0x09` | Disable target output | — |
| `0x0A` | Set detection sensitivity: **Low** | — |
| `0x0B` | Set detection sensitivity: **Medium** | — |
| `0x0C` | Set detection sensitivity: **High** | — |
| `0x0D` | Get detection sensitivity | Radar replies with `0x0A0E` |
| `0x0E` | Set trigger speed: **Slow** | — |
| `0x0F` | Set trigger speed: **Medium** | — |
| `0x10` | Set trigger speed: **Fast** | — |
| `0x11` | Get trigger speed | Radar replies with `0x0A0F` |
| `0x12` | Get Z-axis range | **3D only**; radar replies with `0x0A10` |
| `0x13` | Set installation mode: **Ceiling (Top)** | **3D only** |
| `0x14` | Set installation mode: **Wall (Side)** | **3D only** |
| `0x15` | Get installation mode | **3D only**; radar replies with `0x0A11` |
| `0x16` | Enable unoccupied low-power mode | — |
| `0x17` | Disable unoccupied low-power mode | — |
| `0x18` | Query unoccupied low-power mode | Radar replies with `0x0A12` |
| `0x19` | Get low-power sleep time | Radar replies with `0x0A13` |
| `0x1A` | Reset presence to unoccupied | Clears active presence state |

---

### 3.2 `0x0202` — Set Noise / Detection Area (Host → Radar)

Configures one rectangular (2D) or cuboid (3D) region at a time.

- **2D (`LEN = 20` / `0x0014`)**:
  - `int32 area_id`
  - `float x_min`, `float x_max`, `float y_min`, `float y_max` (meters)
- **3D (`LEN = 28` / `0x001C`)**:
  - `int32 area_id`
  - `float x_min`, `float x_max`, `float y_min`, `float y_max`, `float z_min`, `float z_max` (meters)
- **Area IDs**: 4 noise areas (`0`–`3`) and 4 detection areas (`4`–`7`).

---

### 3.3 `0x0203` — Set Hold Delay Time (Host → Radar)

- Payload (`LEN = 4`): `uint32 pwm_delay` (seconds; radar default is `30 s`).

### 3.4 `0x0204` — Set Z-Axis Range (Host → Radar, 3D Only)

- Payload (`LEN = 8`): `float z_min`, `float z_max` (meters).

### 3.5 `0x0205` — Set Low-Power Sleep Time (Host → Radar)

- Payload (`LEN = 4`): `uint32 waitingPeriod` (milliseconds; radar default is `500 ms`).

---

### 3.6 `0x0A04` / `0x0A08` — Target & Point-Cloud Coordinates (Radar → Host)

- `0x0A04`: Tracked human target coordinates (`MSG_IND_HUMAN_DETECTION_*_TGT_RES`).
- `0x0A08`: Raw point-cloud data.

#### 2D Payload Layout

| Field | Size | Type | Description |
|---|---:|---|---|
| `target_num` | 4 bytes | `int32` | Number of targets/points `N` |
| `x[0..N-1]` | 4 bytes | `float` | X coordinate (m) |
| `y[0..N-1]` | 4 bytes | `float` | Y coordinate (m) |
| `dop_idx[0..N-1]` | 4 bytes | `int32` | Doppler velocity index |
| `cluster_id[0..N-1]` | 4 bytes | `int32` | Cluster/target ID |

#### 3D Payload Layout

| Field | Size | Type | Description |
|---|---:|---|---|
| `target_num` | 4 bytes | `int32` | Number of targets/points `N` |
| `x[0..N-1]` | 4 bytes | `float` | X coordinate (m) |
| `y[0..N-1]` | 4 bytes | `float` | Y coordinate (m) |
| `z[0..N-1]` | 4 bytes | `float` | Z coordinate (m) |
| `dop_idx[0..N-1]` | 4 bytes | `int32` | Doppler velocity index |
| `cluster_id[0..N-1]` | 4 bytes | `int32` | Cluster/target ID |

> **Firmware compatibility note**: In practice, some 3D `0x0A04` target firmware builds omit `cluster_id` (16 bytes per target: `x, y, z, dop_idx`), while `0x0A08` SPI point-cloud frames carry the full 20-byte structure (`x, y, z, dop_idx, cluster_id`). [emotion_radar.cpp](file:///Users/linknlink/dev/projects/emotion_ultra_esphome/components/emotion_radar/emotion_radar.cpp#L92-L109) handles both 16-byte and 20-byte `0x0A04` target payloads automatically, and [emotion_radar_spi.cpp](file:///Users/linknlink/dev/projects/emotion_ultra_esphome/components/emotion_radar/emotion_radar_spi.cpp) decodes the 20-byte `emotion_radar_point_t` layout for `0x0A08`.

---

### 3.7 `0x0A0A` — Zone Occupancy Status (Radar → Host)

- Payload (`LEN = 16`):

| Field | Size | Type | Description |
|---|---:|---|---|
| `detection_state_area0` | 4 bytes | `uint32` | Zone 0 occupancy (`1` = occupied, `0` = unoccupied) |
| `detection_state_area1` | 4 bytes | `uint32` | Zone 1 occupancy (`1` = occupied, `0` = unoccupied) |
| `detection_state_area2` | 4 bytes | `uint32` | Zone 2 occupancy (`1` = occupied, `0` = unoccupied) |
| `detection_state_area3` | 4 bytes | `uint32` | Zone 3 occupancy (`1` = occupied, `0` = unoccupied) |

---

### 3.8 `0x0A0B` / `0x0A0C` — Report Noise / Detection Areas (Radar → Host)

Sent in response to `0x0201` command `0x02` (`0x0A0B` reports the 4 noise areas; `0x0A0C` reports the 4 detection areas):

- **2D**: 4 consecutive structs of `{ float x_min, x_max, y_min, y_max }` (`LEN = 64`).
- **3D**: 4 consecutive structs of `{ float x_min, x_max, y_min, y_max, z_min, z_max }` (`LEN = 96`).

---

### 3.9 `0x0A0D`–`0x0A14` — Parameter & Status Responses (Radar → Host)

| `TYPE` | Field | Type | Values / Units |
|---|---|---|---|
| `0x0A0D` | `pwmDelayTimer` | `uint32` (4 B) | Hold delay time in seconds |
| `0x0A0E` | `detectSensitivity` | `uint8` / `int32` | `0`: Low, `1`: Medium, `2`: High |
| `0x0A0F` | `detectTrigger` | `uint8` / `int32` | `0`: Slow, `1`: Medium, `2`: Fast |
| `0x0A10` | `z_min`, `z_max` | `float[2]` (8 B) | Z-axis range in meters (**3D only**) |
| `0x0A11` | `installSite` | `uint8` / `int32` | `0`: Ceiling (top), `1`: Wall (side) (**3D only**) |
| `0x0A12` | `lowPowerMode` | `uint8` / `uint32` | `0`: Disabled, `1`: Enabled |
| `0x0A13` | `waitingPeriod` | `uint32` | Low-power sleep time in milliseconds |
| `0x0A14` | `detectStateMessager` | `uint8` | `0`: Unoccupied low-power mode, `1`: Normal mode (emitted on mode switch) |
