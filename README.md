# ESP Audio Link

High-performance, low-latency **USB Audio Class (UAC 1.0 / UAC 2.0)** full-duplex stereo audio interface firmware for the **M5Stack CoreS3** (ESP32-S3) stacked with the **M5Stack Module Audio** (SKU: M144).

ESP Audio Link turns the CoreS3 into a standalone USB sound card featuring 16/24-bit PCM streaming up to 48 kHz, zero-latency analog hardware monitoring, flexible analog input/output routing, and real-time capacitive touchscreen control.

---

## Features

- **Dual USB Audio Class Support**:
  - **UAC 1.0**: Driverless plug-and-play across all legacy and embedded USB hosts (VID: `0x303A`, PID: `0x4010`). Static configuration descriptor generated dynamically for the selected rate and bit depth.
  - **UAC 2.0**: High-resolution modern audio class with programmable clock entity (VID: `0x303A`, PID: `0x4020`). Supports host-driven sample rate changes and dynamic alternate-setting switching between 16-bit (Alt 1) and 24-bit (Alt 2) stereo PCM.
- **Full-Duplex Isochronous Streaming**:
  - Playback (Speaker / DAC): Adaptive isochronous OUT endpoint (`0x01`).
  - Capture (Microphone / ADC): Asynchronous isochronous IN endpoint (`0x81`).
  - Supported sample rates: `16,000 Hz`, `32,000 Hz`, `44,100 Hz`, `48,000 Hz`.
  - Supported bit depths: `16-bit` (2 bytes/sample) and `24-bit` (packed 3 bytes/sample).
- **M5Stack Module Audio (M144) Integration**:
  - **ES8388 Stereo Codec** (`0x10`): 24-bit audio DAC/ADC on I2S with hardware PGA input stage.
  - **STM32G030 Coprocessor** (`0x33`): Programmable analog jack switching, headset microphone routing, electret microphone bias, and headphone jack insertion sensing.
- **Hardware Zero-Latency Analog Bypass**:
  - Direct post-PGA analog mixer monitoring inside the ES8388 codec.
  - Routes analog input directly to the headphone amplifier with zero round-trip latency, independent of USB streaming state.
- **Comprehensive Analog I/O Configuration**:
  - **Input Source**: J1 TRS Line In (0 V bias), J1 TRS Electret Mic (+3.3 V bias), or J2 TRRS Headset Mic.
  - **Input Analog Gain**: Configurable analog PGA (`0 dB`, `+6 dB`, `+12 dB`, `+18 dB`, `+24 dB`).
  - **Input Channel Mapping**: Stereo (Tip=L, Ring=R), Mono Tip-L, Mono Ring-R, Swap L/R.
  - **Headphone Jack Wiring**: CTIA (4-pole TRRS standard) or TRS / OMTP (3-pole stereo TRS / OMTP headset).
  - **Output Modes**: Stereo, Mono sum `(L+R)/2`, Swap L/R, or Mono Inverted-R (180° phase inversion on ROUT1 for sleeve noise cancellation).
  - **Insertion Detection**: Hardware polling of the J2 headphone jack insertion sensor with live UI feedback.
- **Bidirectional Volume & Mute Synchronization**:
  - USB host volume and mute requests (UAC Feature Unit) update the ES8388 hardware volume and touchscreen slider in real time.
  - Local touchscreen volume adjustments synchronize back to the USB host.
- **Dual-Screen Touchscreen HMI (LVGL v9)**:
  - 320x240 ILI9342 LCD + FT6336 capacitive touch.
  - Screen 1: USB Protocol selection (UAC 1.0 / UAC 2.0), Sample Rate, Bit Depth, Apply button, Analog Bypass toggle, Volume slider, and connection state pill.
  - Screen 2: Headphone Jack wiring, Output mode, Input source, Input channel routing, Input PGA gain, and Headphone insertion status pill.
- **Low-Noise Acoustic Design**:
  - CoreS3 onboard speaker (AW88298) and onboard microphone (ES7210) powered down to prevent I2S pin contention.
  - SY7088 5 V boost converter disabled to eliminate switching ripple on the analog 3.3 V audio rail.
  - Dedicated hardware I2C glitch filter (175 ns) to reject 12.288 MHz I2S MCLK crosstalk.

---

## Hardware Configuration

### Required Hardware

1. **M5Stack CoreS3** (ESP32-S3 dual-core, 16 MB QIO Flash, 8 MB Quad PSRAM, ILI9342 LCD, FT6336 touch).
2. **M5Stack Module Audio** (SKU: `M144`) stacked onto the CoreS3 M-Bus header.
3. USB Type-C cable connected to the CoreS3 Type-C port for bootloader flashing (`/dev/ttyACM0`) and USB audio streaming.
4. Optional USB-to-UART bridge connected to CoreS3 UART0 (`GPIO43/44`) for runtime application logs.

### Module Audio Switch Setting

Set the internal slide switch **S1** on the M5Stack Module Audio to **Configuration B**:

| M-Bus Pin | ESP32-S3 GPIO | Signal | S1 Setting |
| :--- | :--- | :--- | :--- |
| **Pin 22** | **GPIO7** | I2S0 MCLK (12.288 MHz master clock) | Config B |
| **Pin 24** | **GPIO0** | I2S0 BCLK (bit clock) | Config B |
| **Pin 21** | **GPIO6** | I2S0 WS / LRCK (word select) | Config B |
| **Pin 23** | **GPIO13** | I2S0 DOUT (DAC playback data) | Config B |
| **Pin 26** | **GPIO14** | I2S0 DIN (ADC capture data) | Config B |

> **IMPORTANT**: Switch S1 must be set to **Config B**. In Config A, MCLK routes to Pin 2, which conflicts with CoreS3 internal peripherals.

### Bus & Control Pinout

| Peripheral | Bus | Pins / Address | Function |
| :--- | :--- | :--- | :--- |
| **I2C Master** | `I2C_NUM_0` | `SDA: GPIO12`, `SCL: GPIO11` (50 kHz) | Shared control bus with 175 ns hardware glitch filter |
| **ES8388 Codec** | I2C | `0x10` (7-bit) / `0x20` (8-bit) | DAC/ADC volume, gain, routing, and bypass registers |
| **STM32G030 Coprocessor** | I2C | `0x33` (7-bit) | Jack mux, electret bias, and insertion detection |
| **Native USB OTG** | USB FS PHY | `D-: GPIO19`, `D+: GPIO20` | Full-speed 12 Mbps UAC 1.0 / UAC 2.0 streaming |
| **Serial Console** | UART0 | `TX: GPIO43`, `RX: GPIO44` | Default logging and bootloader console |
| **MicroSD CS** | SPI3 | `GPIO4` | Pulled high to prevent SPI3 bus contention |

---

## Software Architecture

### FreeRTOS Core & Task Allocation

```
+--------------------------------------------------------------------------------+
|                                ESP32-S3 DUAL-CORE                              |
+---------------------------------------+----------------------------------------+
|                CORE 0                 |                 CORE 1                 |
| (Hard Real-Time Audio & USB Engine)   | (Touchscreen HMI & Codec Worker Tasks) |
+---------------------------------------+----------------------------------------+
| Priority 21: tinyusb_device_task      | Priority 5: esp_lvgl_adapter (UI task) |
| Priority 19: audio_spk_stream_task    | Priority 5: apply_worker_task          |
| Priority 19: audio_mic_stream_task    | Priority 5: io_worker_task (400 ms)    |
+---------------------------------------+----------------------------------------+
```

- **Core 0** executes USB isochronous transfers and real-time I2S double-buffering. USB endpoints and I2S ringbuffers operate with prefilled margins to ensure glitch-free transfers.
- **Core 1** runs LVGL v9 rendering, touch input handling, asynchronous USB protocol re-enumeration workers, and periodic headphone jack polling.

### Audio Pipeline

```
[USB Host]
    | (1 ms Isochronous Adaptive OUT, EP 0x01)
    v
[TinyUSB Device FIFO]
    | (Pre-buffered Audio Frame)
    v
[audio_spk_stream_task]
    | (Packed 16/24-bit PCM)
    v
[I2S0 DMA Transmit]
    | (GPIO13 DOUT)
    v
[ES8388 DAC] ===> (Optional Analog Bypass Mixer) ===> [Headphone Out (J2)]
    ^
    | (GPIO14 DIN)
[ES8388 ADC] <=== [Input Stage (PGA: 0..24 dB)] <=== [J1 Line / Mic or J2 TRRS]
    | (Packed 16/24-bit PCM)
    v
[I2S0 DMA Receive]
    | (audio_mic_stream_task)
    v
[TinyUSB Device FIFO]
    | (1 ms Isochronous Async IN, EP 0x81)
    v
[USB Host]
```

---

## Touchscreen UI Guide

The 320x240 LCD interface provides two primary configuration screens accessible via the top navigation toggle button:

### Screen 1: USB & Protocol

- **UAC Version Toggle** (`UAC 1.0` / `UAC 2.0`): Selects the active USB Audio Class profile.
- **Sample Rate Buttons**: `16 kHz`, `32 kHz`, `44.1 kHz`, `48 kHz`.
- **Bit Depth Buttons**: `16-bit`, `24-bit`.
- **APPLY Button**: Stages protocol parameters, soft-detaches the USB PHY, reconfigures the ES8388 sample clocks, updates USB descriptors, and re-attaches to the host.
- **Analog Bypass Switch**: Enables/disables zero-latency direct hardware input monitoring.
- **Volume Slider & Mute**: Controls headphone amplifier gain (`0..100%`) and mute state.
- **Status Pills**: Live display of USB link state (`DETACHED`, `MOUNTED`, `SUSPENDED`, `STREAMING`) and headphone jack insertion (`DET` / `---`).

### Screen 2: I/O & Jack Config

- **Headphone Jack**: Select between `TRS / OMTP` (stereo headphones / OMTP) and `CTIA 4-POLE` (standard TRRS headset).
- **Output Mode**:
  - `STEREO`: Normal left/right stereo.
  - `MONO`: Summed `(L+R)/2` sent to both channels.
  - `SWAP`: Inverted left/right channels.
  - `INV-R`: Summed mono on left with 180° phase inversion on right for differential noise cancellation.
- **Input Source**:
  - `TRS LINE`: J1 3.5 mm jack, 0 V bias for line-level signals and instruments.
  - `TRS MIC`: J1 3.5 mm jack with +3.3 V bias for electret microphones.
  - `TRRS MIC`: J2 3.5 mm headset microphone path.
- **Input Channel**: `STEREO`, `TIP-L`, `RING-R`, `SWAP`.
- **Input Gain**: Analog PGA boost (`0dB`, `+6dB`, `+12dB`, `+18dB`, `+24dB`).

---

## Getting Started

### Prerequisites

- **ESP-IDF v5.4 or later** installed and configured in your environment.
- Python 3.10+ with standard ESP-IDF build dependencies.

### Clone the Repository

```bash
git clone https://github.com/your-org/esp-audio-link.git
cd esp-audio-link
```

### Set Target and Build

```bash
idf.py set-target esp32s3
idf.py build
```

### Flash and Monitor

1. Connect the CoreS3 USB Type-C port to your host computer.
2. Enter ROM bootloader download mode: press and hold the reset button until the internal green LED illuminates.
3. Flash the firmware and open the serial monitor:

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

> **Note**: While in download mode, the device enumerates as USB Serial/JTAG on `/dev/ttyACM0`. After boot, the firmware takes ownership of the native USB PHY for UAC 1.0 / UAC 2.0 streaming, and serial console logs route to UART0 (`GPIO43/44`).

---

## Host Operating System Compatibility

| Operating System | UAC 1.0 Support | UAC 2.0 Support | Notes |
| :--- | :--- | :--- | :--- |
| **Linux** | Native | Native | Kernel `snd-usb-audio`. Compatible with ALSA, PulseAudio, PipeWire, and JACK. |
| **macOS** | Native | Native | Driverless CoreAudio integration. Full sample rate and bit depth support. |
| **Windows 10/11** | Native | Native | Microsoft class driver `usbaudio2.sys`. Supports WASAPI exclusive and ASIO4ALL. |
| **Android / iOS** | Native | Native | USB OTG audio device recognized immediately without configuration. |

---

## License

This project is licensed under the MIT License. See [LICENSE](LICENSE) for details.
