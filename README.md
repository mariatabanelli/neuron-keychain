# Neuron keychain

A single simulated neuron on a keyring. It runs on a 1.28" round touch display (Waveshare ESP32-S3-Touch-LCD-1.28) in a 3D-printed case with a LiPo battery. Touch it to stimulate it, shake it to add noise, or feed it a real night of sleep EEG and watch it fire.

![The neuron keychain in its brain case, resting at -70 mV](media/brain-home.jpg)

![Touching the screen makes the neuron fire](media/touch-demo.gif)

## What it does

- **Home screen:** membrane voltage in mV, a spike counter, and spikes drawn around the ring as they happen.
- **Tap** sends a short current pulse. **Hold** sends a steady current. **Shake** adds noise through the board's motion sensor.
- **Two models, switchable on the device:** leaky integrate-and-fire (LIF) and Hodgkin-Huxley (squid axon, 1952).
- **Parameters screen:** swipe to reach six dials. Tap moves to the next dial, drag changes the value.
- **EEG mode:** a laptop turns public sleep EEG (PhysioNet Sleep-EDF) into an input current and sends it over Wi-Fi with OSC. The device shows the incoming signal and the sleep stage.
- **OSC out:** `/neuron/v` (voltage, every frame) and `/neuron/spike` (on each spike), for visuals in TouchDesigner or anything else that reads OSC.
- **Battery:** deep sleep when idle, wakes on touch, voltage shown at the top of the screen.

| Parameters | EEG mode | EEG mode, firing |
|---|---|---|
| ![Parameters screen showing the model set to LIF](media/brain-params.jpg) | ![EEG mode showing the incoming signal over a brain outline](media/brain-eeg.jpg) | ![EEG mode with spikes on the ring](media/brain-eeg-spikes.jpg) |

## Two cases

The same board and battery fit two printed cases.

**Brain case.** The top half is a brain surface that holds the battery. The flat plate underneath holds the screen. Files in `case/brain/`.

| Screen side | Brain side |
|---|---|
| ![Brain case, screen side, with the screen off](media/brain-case-front.jpg) | ![Brain case from above](media/brain-case-top.jpg) |

**Square case.** A rounded square, 46 x 50 mm, with a keyring loop. Files in `case/`.

## Parts

| Part | Qty | Notes |
|---|---|---|
| Waveshare ESP32-S3-Touch-LCD-1.28 | 1 | Round 240 x 240 display, touch and motion sensor on one board |
| LiPo cell, 3.7 V 1000 mAh, size 803040 | 1 | About 9 x 30 x 44 mm. The plug must match the board's battery socket |
| M2 x 16 mm self-tapping screws | 4 | Head under 4 mm wide |
| Printed case | 2 pieces | Square: `case/bezel.stl` and `case/shell.stl`. Brain: the top and bottom files in `case/brain/` |

## Print the case

The case is parametric (CadQuery). The dimensions come from Waveshare's STEP file for the board.

- `case/bezel.stl`: front ring. Print with the front face down.
- `case/shell.stl`: back, with the battery pocket, USB-C slot and keyring loop. Print with the open side up.
- 0.2 mm layers. No supports needed, except possibly under the loop.
- `case/neuron_case.py` regenerates both parts if your battery is a different size.
- `case/neuron_case.step` holds the full assembly for checking the fit.

Assembly: board into the bezel with the glass first, battery into the shell, close, then four screws from the back.

### Brain case

- `case/brain/brain_big_top.stl` and `brain_big_bottom.stl`: for the 1000 mAh cell (9 x 30 x 44 mm).
- `case/brain/brain_small_top.stl` and `brain_small_bottom.stl`: for a 500 mAh cell (5 x 30 x 35 mm).
- `case/brain/brain_case.py`: the script that generates both versions.

The board sits in the bottom plate with the glass facing out, and the battery sits in the brain half.

## Flash the firmware

1. Open `firmware/NeuronKeychain/NeuronKeychain.ino` in the Arduino IDE.
2. Install the board package "esp32 by Espressif" (3.1.x) and the library "GFX Library for Arduino".
3. Board settings: ESP32S3 Dev Module, USB CDC On Boot enabled, Flash 16MB, PSRAM QSPI, Partition 16M (3MB APP).
4. Create `firmware/NeuronKeychain/secrets.h`. It is kept out of the repo because it holds your Wi-Fi details:

       #define WIFI_SSID "your-wifi-name"
       #define WIFI_PASS "your-wifi-password"
       #define LAPTOP_IP "192.168.0.10"
       #define OSC_OUT_PORT 9000
       #define OSC_IN_PORT 9001

   The IP address and port numbers above are examples. Use your laptop's address and the ports set in `eeg_to_current.py`. Leave `WIFI_SSID` as `"your-wifi-name"` to run without Wi-Fi.
5. Upload.

## Run the model on a laptop

    pip install numpy matplotlib mne python-osc
    python lif_neuron.py
    python eeg_to_current.py --demo     # synthetic, no download
    python eeg_to_current.py            # real data, downloads about 50 MB from PhysioNet

- `lif_neuron.py`: the leaky integrate-and-fire model with tap, hold and shake scenarios. The same equations run on the device.
- `eeg_to_current.py`: sleep EEG to band powers per 30 seconds to an input current for the neuron, with optional OSC streaming.

## Folders

- `firmware/`: ESP32-S3 Arduino sketch.
- `case/`: printable case, STEP and CadQuery source.
- `touchdesigner/`: visuals driven by the device's spikes.
- `media/`: photos and video.
