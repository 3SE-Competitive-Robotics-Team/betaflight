# firefly_serial_protocol

This firmware is for the BMI270 batch of the BETAFPV Matrix 1S 5IN1 II. The board
reports `BETAFPVG473_V2`, firmware `e92c10887` and target config `6703db5`.
The Firefly target adds the factory board yaw of −135° to the target's existing
sensor alignment and selects the internal oscillator. Preserve the board's CLI
backup, including its individual accelerometer calibration and receiver modes.

## Build

From the firmware repository root:

```sh
make configs
make arm_sdk_install
make CONFIG_DIR=src/firefly BETAFPVG473_V2_BMI270
```

The HEX file is written to `obj/` (see the final build message).
After flashing, restore the original board's saved settings, including its 12 motor poles,
ARM switch, accelerometer calibration, and VTX table. For bench commissioning,
remove the props. Check that `status` identifies both
sensors as BMI270 and that roll, pitch and yaw in Setup follow the board. Verify
the receiver, motor mapping and factory settings against the board's backup.

## USB connection

Connect the Matrix USB data port to a USB host port on the Orange Pi. The USB
virtual serial port starts in Betaflight configuration mode at each boot and
enumeration. Configurator and the companion use this port one at a time.

With the flight controller disarmed, open the CDC device in raw binary mode.
Send the native MSPv2 request `MSP2_FIREFLY_ENTER` (fork-local ID `0x3F01`,
flags zero, empty payload). Wait for the complete ACK before sending Firefly
frames. Keep any bytes following the ACK as the beginning of the IMU stream.

| USB exchange | Bytes (hex) |
|---|---|
| Enter request | `24 58 3c 00 01 3f 00 00 ab` |
| Enter ACK | `24 58 3e 00 01 3f 00 00 ab` |
| Read-only heartbeat | `46 48 a6 6e` |

While reading IMU alone, send a heartbeat every 250 ms. Each valid heartbeat
or control frame renews the USB session for one second. Only a fresh control
frame renews the 100 ms control timeout. On disconnect, reboot or session
expiry the port resumes MSP. To switch back with the cable connected, stop
the companion, wait just over one second, then connect Configurator.

## Firefly frames

Each direction has a two-byte ASCII header, a fixed-size payload and a two-byte
CRC. All integers are little-endian. CRC-16/XMODEM covers the header and payload
(polynomial 0x1021, initial value 0, no reflection or final XOR). After a CRC
failure, scan for the next header, including headers inside the rejected bytes.

| Direction | Bytes | Fields in transmission order |
|---|---:|---|
| Matrix → companion | 20 | `FI`, uint32 snapshot time in µs, three int16 acceleration values in milli-g, three int16 angular rates in 0.1°/s, uint16 CRC |
| Matrix → companion | 68 | `FT`, flight snapshot (below), uint16 CRC |
| Companion → Matrix | 12 | `FC`, four uint16 RC values in µs (roll, pitch, yaw, throttle), uint16 CRC |
| Companion → Matrix | 4 | `FH`, uint16 CRC |

The IMU frame carries Betaflight's aligned, calibrated, filtered X/Y/Z values.
The timestamp is the start time of the accelerometer update that read the
sample. The gyro fields are the latest filtered rates at this update. The
BMI270 uses its own sampling clock. The host unwraps the 32-bit FC clock
(about 71.6 minutes) and establishes a new clock mapping after reboot.
Streaming starts after sensor calibration. Each successful accelerometer update
can emit a frame. A full USB TX buffer drops that snapshot.

For example, the following command encodes 1234, 1500, 1777 and 1000 µs:

```text
46 43 d2 04 dc 05 f1 06 e8 03 9c 75
```

## Flight snapshots

The low-priority serial task drains control input first. Every 200 ms it can send one
`FT` frame using cached values. It skips missed slots and leaves 160 TX bytes for
eight IMU frames. Slot numbers start at one per USB session and advance over drops.
All offsets below include the two header bytes. The capture clock is shared with `FI`.

| Offset | Little-endian fields |
|---:|---|
| 2 | u32 capture time (µs), u32 slot |
| 10 | 3 × i16 Betaflight roll, pitch, yaw (0.1°) |
| 16 | 4 × u16 effective RX channels (µs, roll/pitch/yaw/throttle) |
| 24 | 4 × u16 motor commands in MSP motor units, zero for absent motors |
| 32 | u16 native flight mode mask, u16 status bits (0 armed, 1 RX signal, 2 companion applied in latest RX update) |
| 36 | u32 arming-disable mask, u8 current failsafe phase, u8 latest disarm reason |
| 42 | u32 latest disarm time (µs), u32 latest failsafe entry time (µs), u8 entry phase (zero before first entry) |
| 51 | u8 battery state, u8 detected cell count, u8 availability mask |
| 54 | u16 voltage (cV), i16 current (cA), u16 consumed charge (mAh), i16 MCU temperature (°C) |
| 62 | u16 minimum ADC voltage (cV), i16 peak ADC current (cA), u16 CRC |

Availability bits 0–5 mark a configured voltage meter, configured current meter with a
detected battery, internal temperature support, a recorded disarm, a voltage sample in
the window, and a current sample in the window. Extrema accumulate at native ADC meter
updates from session start or the previous transmitted snapshot. USB congestion extends
the window. MCU temperature updates at 1 Hz. Event latches retain the latest occurrence
of each type since boot, including events between snapshots. Event clocks wrap at 2³² µs.
Mode and arming masks follow [runtime_config.h](../src/main/fc/runtime_config.h),
failsafe phases follow [failsafe.h](../src/main/flight/failsafe.h), and disarm codes follow
[core.h](../src/main/fc/core.h).

## Control authority

Assign `FIREFLY CONTROL` in Modes to a separate physical ELRS switch. Keep ARM
on its existing radio switch and `msp_override_channels_mask` at zero. Use
fresh commands at 50 Hz as a starting point. The firmware accepts a complete
CRC-valid command only when all four values are in 1000–2000 µs.

With switch arming, an armed FC applies these four channels during normal CRSF
receiver processing while the receiver is healthy, the mode is active and the
command is less than 100 ms old. AUX channels always come from the receiver.
Releasing the switch or expiring the command selects live radio channels at
the next receiver update. Receiver loss follows Betaflight failsafe. On the
props-off bench, verify manual takeover, sender timeout and receiver loss
separately before using the link in flight.
