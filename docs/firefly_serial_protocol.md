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

## UART1

Connect TX1 to the companion RX, RX1 to the companion TX, and GND to GND. Use
460800 baud, 8 data bits, one stop bit and no parity. The firmware opens UART1
when it is unassigned or assigned the Firefly serial function (2097152).
UART2 serves the VTX and UART3 serves the ELRS receiver.

Each direction has a two-byte ASCII header, a fixed-size payload and a two-byte
CRC. All integers are little-endian. CRC-16/XMODEM covers the header and payload
(polynomial 0x1021, initial value 0, no reflection or final XOR). After a CRC
failure, scan for the next header, including headers inside the rejected bytes.

| Direction | Bytes | Fields in transmission order |
|---|---:|---|
| Matrix → companion | 20 | `FI`, uint32 snapshot time in µs, three int16 acceleration values in milli-g, three int16 angular rates in 0.1°/s, uint16 CRC |
| Companion → Matrix | 12 | `FC`, four uint16 RC values in µs (roll, pitch, yaw, throttle), uint16 CRC |

The IMU frame carries Betaflight's aligned, calibrated, filtered X/Y/Z values.
The timestamp is the start time of the accelerometer update that read the
sample. The gyro fields are the latest filtered rates at this update. The
BMI270 uses its own sampling clock. The host unwraps the 32-bit FC clock
(about 71.6 minutes) and establishes a new clock mapping after reboot.
Streaming starts after sensor calibration. Each successful accelerometer update
can emit a frame. A full UART TX buffer drops that snapshot.

For example, the following command encodes 1234, 1500, 1777 and 1000 µs:

```text
46 43 d2 04 dc 05 f1 06 e8 03 9c 75
```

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
