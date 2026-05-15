# CH346 FIFO Host

This is a minimal PyQt6 desktop app for your `HC32F460 + CH346` readout flow.

## What it does

- Enumerates and connects to a `CH346` device with the vendor DLL
- Reads FIFO data over USB in a background thread
- Reassembles frames using your MCU frame size: `32256` bytes by default
- Parses the last 8 bytes of each frame as:
  - `4-byte little-endian frame number`
  - `4-byte trailer`, expected `0x0D0A0000`
- Displays the latest frame summary and the first 16 ADC samples
- Saves the raw byte stream to a `.bin` file
- Opens a serial port at `115200` and shows MCU log output in the UI
- Supports log timestamps and a one-click log clear button
- Optionally sends:
  - `RD + 4-byte little-endian frame count`
  - `RC`

## Notes about start/stop

Your current MCU firmware enters readout mode from `USART1`, not from FIFO.

That means:

- `Start Read` starts USB receiving on the PC side
- `Open UART` connects to the MCU UART and starts showing received log lines
- `Send RD` is the optional control path if your board exposes the MCU UART to the PC
- `Send RC` sends the record-mode command used by your firmware
- `Stop Read` only stops the PC reader; it does not stop the MCU readout loop in the current firmware

## Install

```bash
py -3 -m pip install PyQt6 pyserial
```

## Run

```bash
py -3 C:\Users\TEST03\Desktop\HC32_DaulSD_CH346_CPU\pc_host\ch346_fifo_host.py
```

## Defaults from your firmware

- Frame size: `32256`
- ADC samples per frame: `16124`
- Sample format: `16-bit little-endian unsigned`
- Trailer: `frame_no (4B) + 0x0D0A0000 (4B)`

## Likely next improvement

If you want, the next step is to add one of these:

1. Auto-export decoded ADC samples to CSV
2. Auto-stop after receiving the requested number of frames
3. A proper MCU control channel integrated into the same app
