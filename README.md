# Master and CAN sensor firmware

Each of the five directories below is an ESP-IDF 6.0.2 application for the original ESP32. Keep the project tree together because the Master and several slaves share headers in `common`. This is bench firmware for evaluating sensor data and stop decisions with the brake and propulsion outputs disconnected.

| App | Firmware source | Measurements | CAN TX / RX GPIO |
| --- | --- | --- | --- |
| `master` | New firmware | Receives, checks and forwards slave measurements. Publishes heartbeat and stop status. | 5 / 4 |
| `slave1` | Reconstructed from the supplied Slave 1 paste. Uses the attached VL53L4CD driver. | LiDAR #1, PT100 #1, Hall #1 pulse-derived speed | 5 / 4 |
| `slave2` | Supplied BNO055 Slave 2 Version 2 project | LiDAR #2, PT100 #2, acceleration, rotation and relative orientation | 16 / 4 |
| `slave3` | GitHub revision [951a5df](https://github.com/pranav-ivaturi/ESP-Multi-Sensor/tree/951a5df7a8e00112849db4eb6110d9cb72b9e073/slave%203) | PT100 #3–4, Hall #2 ADC and digital level | 5 / 4 |
| `slave4` | GitHub revision [951a5df](https://github.com/pranav-ivaturi/ESP-Multi-Sensor/tree/951a5df7a8e00112849db4eb6110d9cb72b9e073/slave%204) | PT100 #5–6, analogue pressure | 5 / 4 |

Slave 1 uses I²C SDA/SCL GPIO 21/22, MAX31865 SCK/MISO/MOSI/CS GPIO 18/19/23/27 and Hall pulse input GPIO 26. The wheel circumference is 0.56549 m with one pulse per revolution, as specified in the paste. Slave 2 keeps MAX31865 CS on GPIO 5. See the individual Slave 2–4 READMEs for the remaining wiring. Slave 3 retains its upstream simulated PT100 mode, which publishes invalid temperature fields. Slave 2 retains its probe-absent setting.

## CAN protocol

Use one **250 kbit/s Classical CAN bus** through the nodes’ CAN transceivers. The four slaves, Master and both BMS units share the CANH/CANL pair. A Telemetry ESP attached to the same pair also uses 250 kbit/s. The sensors and Master telemetry use standard 11-bit IDs and eight-byte payloads. The BMS units use extended 29-bit IDs. Multi-byte integers are big-endian. The Master copies sensor payloads byte for byte under its own IDs. A Telemetry ESP should subscribe to the **Master CAN ID** column and the heartbeat, status and BMS forwarding IDs below.

| Slave CAN ID | Master CAN ID | Measurement and payload |
| --- | --- | --- |
| `0x110` | `0x510` | Slave 1. Bytes 0–1 LiDAR mm, 2–3 signed PT100 °C ×10, 4–5 Hall speed cm/s, byte 6 flags, byte 7 sequence. Flag bits 0/1/2 mark LiDAR/PT100/speed valid, bit 3 clearance calibrated, bit 4 clearance outside band, bit 5 PT100 above 120 °C. |
| `0x200` | `0x503` | PT100 #2 signed °C ×100 in bytes 0–1, fault byte 4, valid bit 0 of byte 6, sequence low byte 7. Invalid value `0x8000`. |
| `0x201` | `0x509` | LiDAR #2 mm in bytes 0–1, valid bit 0 of byte 4, sequence bytes 6–7. Invalid value `0xFFFF`. |
| `0x203` | `0x50B` | BNO055 signed X/Y/Z acceleration in bytes 0–5, units of 0.01 m/s², valid bit 0 of byte 6, sequence low byte 7. |
| `0x204` | `0x50C` | BNO055 signed X/Y/Z gyro in bytes 0–5, units of 1/16 deg/s, valid bit 0 of byte 6, sequence low byte 7. |
| `0x205` | `0x511` | BNO055 signed relative roll/pitch/yaw in bytes 0–5, degrees ×100, valid bit 0 of byte 6, sequence low byte 7. |
| `0x300`–`0x302` | `0x504`–`0x506` | Slave 3 temperatures, Hall #2 and status. Layouts in the Slave 3 README. |
| `0x400`–`0x401` | `0x507`–`0x508` | Slave 4 temperatures and pressure. Layouts in the Slave 4 README. |

### BMS acquisition and telemetry

The Master receives the BMS traffic directly on GPIO 5/4 through its existing CAN transceiver. The Daly LV BMS uses extended request ID `0x18CC0140` and reply ID `0x18CC4001`, where `CC` is the command. The Master probes `0x90` every 40 ms during startup until a pack reply arrives or 60 seconds pass. It then polls the seven commands below on an approximately two-second cycle. The TOPBMS HV BMS publishes groups on extended ID `0xF5`. The Master sends only the connected and CAN-OK handshake values on extended ID `0xF4` (commands `0x10` and `0x1C`, value `0x0002`). Channel state and stored defaults are received as measurements.

| BMS source | Master CAN ID | Payload retained |
| --- | --- | --- |
| Daly `0x90` | `0x520` | Pack voltage at bytes 0–1 in 0.1 V, current at bytes 4–5 with offset 30000 in 0.1 A, SOC at bytes 6–7 in 0.1%. |
| Daly `0x91` | `0x521` | Cell voltage extrema and cell indices. |
| Daly `0x92` | `0x522` | Temperature extrema and sensor indices. |
| Daly `0x93` | `0x523` | Charge state, MOS states, life counter and remaining capacity. |
| Daly `0x94` | `0x524` | Pack status including charger and load state. |
| Daly `0x95` | `0x525` | Cell millivolts. Each part is forwarded with its original part number in byte 0. |
| Daly `0x98` | `0x526` | Fault bytes. |
| TOPBMS group `0x03` | `0x528` | Voltage, signed current and signed power at byte offsets 1, 3 and 5 in 0.1 V, 0.1 A and 0.1 kW. |
| TOPBMS group `0x04` | `0x529` | Usage capacity, SOC and charge capacity at byte offsets 1, 3 and 5. SOC scaling awaits comparison with the BMS display, so the field is forwarded raw. |
| TOPBMS group `0x06` | `0x52A` | Status word at bytes 3–4. Bit 8 is the reported live channel state. |
| TOPBMS group `0x07` | `0x52B` | First three cell voltages in mV. |
| TOPBMS group `0x54` | `0x52C` | Settings, including the stored default channel state in byte 7. |

TOPBMS group number stays in byte 0. Seven-byte TOPBMS packets are zero-padded at byte 7 when forwarded. Group `0x54` requires all eight bytes. BMS status in the Master heartbeat companion frame describes freshness of the pack readings. It does not assert electrical health.

### Master heartbeat and stop request status

- `0x50D` Master heartbeat is `4D 53 54 31 00 00 00 00`, sent once per second independent of sensor traffic.
- `0x601` Telemetry ESP bench stop request is `45 53 54 31 RR RR 00 00`. Bytes 4–5 are a nonzero request number. For example, `45 53 54 31 00 01 00 00` requests a stop with identifier 1. Use this only on the isolated bench CAN bus. The frame format identifies a request and has no sender authentication. A request cannot clear the latch.
- `0x512` Master status is sent on change and once per second. Any set stop fault bit indicates a latched request. A restart clears the latch, and persistent faults can latch again. Byte offsets are zero-based.

| Status byte | Meaning |
| --- | --- |
| 0 | Protocol version `1`. |
| 1 | Latched stop faults. Bits 0–6 are remote request, SDC unhealthy, close clearance, LIM over 120 °C, two or more PT100s invalid, Hall unavailable, IMU unavailable or out of bounds. |
| 2 | Current invalid or stale PT100s, bits 0–5 for channels 1–6. |
| 3 | Bits 0–3 are fresh traffic from Slaves 1–4. Bit 4 is SDC input enabled, bit 5 is SDC unhealthy. Bits 6 and 7 indicate a fresh TOPBMS HV and Daly LV pack sample respectively. Each bit clears after five seconds without its pack frame. |
| 4 | Fresh valid sensor bits 0–6 are LiDAR #1, LiDAR #2, Hall #1 speed, Hall #2 ADC, acceleration, gyro and orientation. Bit 7 means startup grace has expired. |
| 5–6 | Last accepted Telemetry request number, or zero before a request. |
| 7 | Event sequence. Increments for each newly latched cause. |

Use `idf.py menuconfig` → **Pod master monitoring** to set the LIM channel mask, close-clearance threshold, optional BNO055 axis limits and optional SDC and motion-expected inputs. Defaults leave hardware-specific values disabled. Sensor-loss evaluation starts after eight seconds and marks samples stale at three seconds by default. Hall #1 is evaluated for loss only when the motion-expected input is configured and high, because a stationary wheel produces no pulses. Hall #2 reports ADC validity, which cannot establish that a sensor is physically connected or that the wheel is turning. Slave 2 reports orientation valid after startup zeroing and a valid quaternion read. The millimetre field cannot by itself establish that either LiDAR detects a 1 mm physical clearance reliably.

The status frame describes a software stop request. Brake application, brake feedback, propulsion cutoff, power-loss behavior, and Pilot/GUI watchdog handling require their own verified interfaces. The two BMS units send directly to the Master on the shared bus. BMS data is forwarded for monitoring. The project defines the CAN interface for the Telemetry ESP. Radio and GUI firmware are outside this project.

### Gate-driver power relay

The relay uses its normally open contact. The Master drives the relay interface through a configurable output. In `idf.py menuconfig` → **Pod master monitoring**, set the verified GPIO and the input level that energizes the relay. The default GPIO is `-1` (unwired). The relay interface must hold its de-energized state during reset, before firmware configures the GPIO. Verify the idle level and switching with a bench load before connecting the gate-driver supply.

Telemetry sends standard CAN ID `0x602` with eight bytes at 250 kbit/s. The payload is `47 44 52 31 SS SS VV 00`, where bytes 4–5 are the big-endian sequence number and byte 6 is `01` for ON or `00` for OFF. For example, `47 44 52 31 00 01 01 00` requests ON with sequence 1. Send a new increasing ON sequence periodically while ON is desired. An interval of 250 ms is suitable with the default 1,000 ms command expiry. The sequence wraps at `65535`. A valid OFF takes effect immediately even if its sequence was repeated. Telemetry can use the last sequence in the reply to resume after a restart.

The GPIO starts de-energized and accepts ON after the Master startup grace period when no stop fault is latched. An expired ON lease or any existing stop fault de-energizes the output. The Master publishes standard CAN ID `0x513` on change and once per second with `47 44 53 31 SS SS FF 00`. Bytes 4–5 report the latest recognized sequence. In byte 6, bits 0–5 report GPIO configured, GPIO commanded ON, active ON request, output inhibited, GPIO error, and sequence present. The GPIO status represents the software output command. Contact feedback and gate-driver supply voltage are unmeasured. The CAN protocol has no sender authentication and is intended for the isolated bench.

## Build

From an ESP-IDF 6.0.2 shell, run these commands in each application directory.

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

For an isolated CAN bench test, observe a slave input identifier and the corresponding byte-identical Master output. Send the example request on `0x601` and check that `0x512` reports fault bit 0 and echoes request 1. Allow the startup grace to expire with two PT100 sources absent and check fault bit 4. If using a listen-only analyzer, provide another normal CAN node to acknowledge transmissions.

All five applications built for ESP32 with ESP-IDF 6.0.2. Host tests with a mocked CAN driver verified the Master’s routing, byte preservation, malformed frame rejection, remote stop handling and fault latching. BMS host tests verified frame filtering, payload forwarding, pack freshness, Daly polling and the TOPBMS handshake. Physical bus and actuator testing remain outstanding. The BMS wiring and TOPBMS SOC scale still need to be verified on the bench.
