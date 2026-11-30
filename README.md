# irmr: Hand Gesture Recognition and Infrared Information System

irmr turns hand gestures seen by a camera into infrared remote-control signals, running entirely on a Raspberry Pi 4B. It is my bachelor thesis project and the code behind my first-author paper [Hand Gesture Recognition and Infrared Information System](https://doi.org/10.1109/ICCC54292.2022.9805963) (ICCC 2022, IEEE). MediaPipe tracks the hand and returns 21 landmarks per frame, a small rule-based classifier turns the landmarks into a gesture, and the Pi replays a previously recorded IR code through an IR LED on a GPIO pin.

**Warning:** the graphs and C++ sources target an old MediaPipe (circa Nov 2019, the `::mediapipe::Status` era, Bazel build). They will not build against current MediaPipe releases as they are. Use at your own risk.

## How it works

```
camera (OpenCV) -> MediaPipe hand detection + hand landmarks (21 points)
                -> finger open/closed rules -> gesture name
                -> irrp.py -p (pigpio) on GPIO 18 -> IR LED -> device
```

1. `mediapipe/examples/desktop/demo_run_graph_main_out.cc` grabs frames from the webcam (or a video file) with OpenCV, flips and converts them, and feeds them to the graph in `mediapipe/graphs/hand_tracking/hand_tracking_desktop_live.pbtxt`. The graph runs MediaPipe's palm detection and hand landmark subgraphs on CPU (TensorFlow Lite) and also exposes the `hand_landmarks` and `hand_rect` streams.
2. For each frame the program decides, per finger, whether it is open. The thumb is compared on the x axis, the other four fingers by comparing the y position of the fingertip joints against the PIP joint. An "Ok" sign is detected by the distance between thumb tip and index tip (below 0.1 in normalised coordinates).
3. The combination of finger states is matched against a list of gestures. For three of them the program calls `irrp.py` (from the pigpio examples) with `-p -g18` to play back one of the codes stored in `codes`.

## Gestures and IR mapping

The classifier recognises these gestures and prints their names: Five, Four, Three, Two, One, Peace or Two, Rock on, Spiderman, Fist, Ok, Thumbs up, Skater. Only three of them are wired to IR output in the code as committed:

| Gesture (finger states) | Recorded code sent |
| --- | --- |
| One (index finger only) | `2` |
| Three (index, middle, ring open; thumb and pinky closed) | `3` |
| Spiderman (thumb, index, pinky open) | `1` |

All other gestures only print their name. The recorded codes are raw pulse/space timings in `ir_send/codes` (keys `1` to `6`, with a roughly 4.5 ms leading pulse and gap, a 32-bit frame in the style of the NEC protocol). They were captured from a remote with `irrp.py -r`. The repo does not say which key each code corresponds to; `ir_send/samsungTV_keymap.toml.bkp` is a backup keymap for a Samsung TV, which suggests that was the target device.

No accuracy or latency measurements are included in this repository. See the paper for the evaluation.

## Hardware

- Raspberry Pi 4B
- USB webcam (OpenCV capture at 640x480)
- IR LED on GPIO 18 for sending (the `irrp.py` playback pin used in the code)
- IR receiver on a GPIO pin for recording remote codes (`irrp.py -r`, and the `ir_hasher` test uses GPIO 17)

## Getting MediaPipe to work on Raspberry Pi

Check [mediapipe.dev](https://mediapipe.dev/) first for the latest version and see if there's a better way to do this. Otherwise my rough guide can be found [here](https://github.com/google/mediapipe/issues/225#issuecomment-648751146). (This is the only thing that worked in my case, but it takes a long time, so maybe try other guides first.)

## Running

This is a research prototype, not a packaged tool. Roughly:

1. Build MediaPipe (old version) on the Pi and copy the contents of `mediapipe/` from this repo over the matching directories of your MediaPipe checkout.
2. Install [pigpio](http://abyz.me.uk/rpi/pigpio/) and start its daemon (`sudo pigpiod`).
3. Record your device's remote buttons: `./irrp.py -r -g4 -fcodes 1 2 3 4 5 6` (GPIO of the receiver after `-g`).
4. Build and run the live hand-tracking example, see `mediapipe/samples/hand-tracking.sh`:
   `bazel run --define MEDIAPIPE_DISABLE_GPU=1 --linkopt=-latomic mediapipe/examples/desktop/hand_tracking:hand_tracking_cpu`
5. The IR calls in `demo_run_graph_main_out.cc` use hard-coded paths (`/home/pi/Desktop/ir_send/...`); change them to where you put `ir_send/`.

## Repository layout

- `mediapipe/examples/desktop/demo_run_graph_main_out.cc`: main program, finger-state rules, gesture matching, IR trigger
- `mediapipe/graphs/hand_tracking/`: hand tracking graphs and subgraphs for the old MediaPipe (`hand_tracking_desktop_live.pbtxt` is the live webcam graph)
- `mediapipe/samples/`: shell scripts and sample videos for running the graphs on files and live
- `ir_send/irrp.py`: record and replay IR codes with pigpio (public domain, by joan2937)
- `ir_send/codes`: the recorded IR codes
- `ir_send/send_ir.c`: experiment sending a fixed NEC-style frame with the ir-slinger library
- `ir_send/ir-hasher/`: pigpio-based IR hasher used to identify received buttons
- `ir_send/samsungTV_keymap.toml.bkp`: backup Linux rc keymap for a Samsung TV

## Cite

```bibtex
@inproceedings{sichereches2022gesture,
  author    = {Siman-Chereches, Christian and Gota, Dan and Fanca, Alexandra and Pop-Puscasiu, Adela and Stan, Ovidiu and Valean, Honoriu and Miclea, Liviu},
  title     = {Hand Gesture Recognition and Infrared Information System},
  booktitle = {2022 23rd International Carpathian Control Conference (ICCC)},
  publisher = {IEEE},
  year      = {2022},
  pages     = {113--118},
  doi       = {10.1109/ICCC54292.2022.9805963}
}
```
