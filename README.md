# Raster Weaver Link

A VCV Rack 2 module for playing [Raster Weaver](https://meltedelectronics.com/raster-weaver/), the modular
video synthesizer, from a Rack patch: CV, clocks and audio in Rack move the picture in Raster Weaver. It
talks to the app over OSC on your network, so you need no MIDI or loopback drivers.

Needs Raster Weaver 0.9.23 or later. Older versions still receive the values, but they don't answer, so
names, Learn and the connection light don't work.

Raster Weaver runs on Windows and macOS. On Linux, the module drives Raster Weaver on another computer on
your network (right-click › **Send to**).

## First run

1. In Raster Weaver, open the **OSC** menu and turn on **Receive OSC on port** (default 9000).
2. Add **Raster Weaver Link** to your patch. The display shows **RASTER WEAVER 0.9.23 · your computer**
   with a green light once the app answers.
3. Turn macro knob 1, and macro 1 moves in Raster Weaver.

If the display says **NO ANSWER**, Raster Weaver isn't running, OSC is off there, or the port differs. For
Raster Weaver on another computer, right-click the module › **Send to**. Every Raster Weaver on the network
that answers is listed there; pick one, or type its address.

## Playing

**Macros 1–8 and crossfade.** The value is the knob plus the CV. Once Raster Weaver answers, each macro
shows its name from there.

**Stage**
- **GO**: button or trigger. Next scene or patch state.
- **PAUSE**: latching button, or a gate (high = paused).
- **PREV / NEXT**: button or trigger. Steps the cue.
- **STATE**: patch state 1–8. The knob plus 1 V per state.
- **CLOCK**: Raster Weaver follows the tempo (shown as BPM). The number of pulses per beat is detected,
  assuming a tempo up to 200 BPM. If the reading is twice or half the real tempo, set the pulses under
  right-click › **Clock pulses per beat**.
- **RESET**: a trigger makes the next beat in Raster Weaver beat 1, so patterns that change on the bar
  line up with your sequencer.
- **RESEND**: sends every value again. You rarely need it: when Raster Weaver restarts, the module notices
  and resends by itself.

## Targets: any control in Raster Weaver

1. Click a target's screen. It asks you to touch a control in Raster Weaver.
2. Move any knob, switch or selector in Raster Weaver. The screen now shows its name, for example
   **Feedback › Zoom**, and BASE is set to where the control is now, so nothing jumps.
3. Patch CV into the target's CV jack.

**BASE** is the resting value; **DEPTH** sets how far the CV moves it. The screen shows the range in the
control's own units (for example **0.90…1.10** for zoom, or degrees for rotation), and the bar shows the
range and the current value. Hover BASE or DEPTH for the same in words.

Click the screen again (or hover it and press Esc) to stop learning; Backspace while hovering clears the
target. A target whose control is no longer there (the module was deleted) turns red. Right-click the
screen for more:
- **Paste OSC address**: from Raster Weaver's right-click › *Copy OSC address* (or hover and press
  Ctrl+V, Cmd+V on a Mac). You can also type an address.
- **Sends**: a value (normal), a whole number (BASE × 10 plus 1 V per step, for `/rw/cue`), or a trigger
  (a message without a value on each pulse at CV, for `/rw/go`, `/rw/cue/next`, or to flip a switch).

## More targets: Raster Weaver Targets

Raster Weaver Targets adds eight targets. Place it directly to the right of Link, or right-click Link ›
**Add 8 more targets**. For more, place another one to its right (or use the same menu item on it): the
numbers continue, 5–12, 13–20 and so on. The targets work as on Link, shown on two lines so names have
room.

It sends where Link sends: Link's **Send to** and **Send rate** apply to the whole chain. A Targets module
that isn't next to Link (or next to a Targets module next to Link) sends nothing; its panel says so.

Duplicating a Targets module copies its targets, as Rack does for every module. Right-click › **Clear all
targets** to start fresh. Only one target learns at a time: starting Learn on one stops it on any other.

## CV ranges

Each CV jack reads 0 to 10 V or −5 to 5 V, and works out which on its own. It reads 0 to 10 V until the
cable goes below 0 V, then −5 to 5 V until you unplug it. Right-click a jack to set it instead.
- Macros and crossfade: 0 to 10 V adds 0 to 1 to the knob; −5 to 5 V covers 0 to 1 from the knob up.
  With the knob at 0, an LFO sweeps the whole range either way.
- Targets: 0 to 10 V moves from BASE to BASE + DEPTH; −5 to 5 V moves BASE up and down by DEPTH.

Values stop at the ends of their range; they never wrap around.

## Audio

Patch Rack audio into **IN** (polyphonic cables are summed):
- **LEVEL**, **BASS** (below about 150 Hz) and **TREBLE** (above about 3 kHz) are envelopes, 0 to 10 V.
- **BEAT** fires a trigger on bass hits. The light next to DECAY flashes dimly on every kick it hears, and
  brightly when BEAT fires.
- **GAIN** scales the input (±5 V audio at 100 % reads about 10 V); **DECAY** sets how fast the envelopes
  fall, 20 ms to 1.5 s.

These are ordinary CV: patch them into a macro, a target or GO. BASS into a target on zoom is a good
start. BEAT into GO changes the scene on every kick, which is usually too often: right-click BEAT ›
**BEAT fires on** › every 4th or 16th kick (the panel shows ÷4, ÷16). RESET also restarts that count, so
it lines up with the bar.

Only control values go over the network, never the sound. Use this when the music is in Rack.
Raster Weaver's own **Audio In** module analyses sound that reaches Raster Weaver's computer (an audio
interface or a file) and needs no Rack.

## What is sent

| Address | Value | From |
|---|---|---|
| `/rw/macro/1` … `/rw/macro/8` | float 0–1 | macros |
| `/rw/xfade` | float 0–1 | crossfade |
| `/rw/go` | none | GO |
| `/rw/cue/next`, `/rw/cue/prev` | none | NEXT, PREV |
| `/rw/state` | int 1–8 | STATE |
| `/rw/pause` | int 0 or 1 | PAUSE |
| `/rw/bpm` | float | CLOCK |
| `/rw/downbeat` | none | RESET |
| a control's address | float 0–1, int, or none | targets |

Sending rules:
- **Only changes are sent**, and at most 60 times a second (right-click › **Send rate**: 30, 60 or 120 Hz),
  however fast the CV moves. Each tick's changes go out as one OSC bundle, so sixteen moving CVs are
  about 60 small packets a second, not audio-rate traffic.
- **Opening a patch sends nothing** until a control changes, so loading a patch doesn't overwrite what
  Raster Weaver is showing.
- Triggers that arrive faster than the send rate are combined (at most 4 per tick).
- All network work runs on the module's own thread, never on Rack's audio thread.

The module also asks Raster Weaver a few questions (`/rw/ping` once a second, `/rw/describe` for names and
units, `/rw/learn` while learning). Raster Weaver's user guide lists them.

## Troubleshooting

- **NO ANSWER**: check that Raster Weaver runs with OSC › Receive OSC on, and that the port matches
  (right-click › Send to). On Windows, allow Raster Weaver on private networks if the firewall asks.
- **Nothing on another computer in Send to**: both computers must be on the same network, and some
  networks (guest Wi-Fi, for example) block the search. Type the address shown in Raster Weaver's OSC
  dialog instead.
- **macOS asks whether Rack may find devices on the local network**: allow it to reach Raster Weaver on
  another computer (System Settings › Privacy & Security › Local Network). Raster Weaver on the same Mac
  works either way.
- **To see exactly what is sent**: the module's display lists each address sent in the last few seconds,
  with its value and the message rate. Raster Weaver's OSC dialog lists what arrives. Without Raster
  Weaver, `tools/osc-listen.py` (Python 3, standard library only) prints everything that arrives on a
  port: `python3 tools/osc-listen.py 9000` (quit Raster Weaver first, as it holds the port).

## Building

Use the standard [Rack SDK](https://vcvrack.com/manual/PluginDevelopmentTutorial) toolchain. The only
extra dependency is the system socket library (Winsock on Windows, linked by the Makefile).

```
make RACK_DIR=<path to Rack-SDK> dist
```

`.github/workflows/build.yml` builds lin-x64, win-x64, mac-x64 and mac-arm64 packages on GitHub Actions.
The modules are tested end to end in Rack against Raster Weaver (in Raster Weaver's own test suite).

The sender thread uses Rack's clock and sleep and a plain pthread on purpose. On Windows, `std::thread`,
`std::chrono` and timed condition-variable waits built with a recent MinGW import 64-bit time functions
that the `libwinpthread-1.dll` shipped with Rack 2 lacks, and the plugin then fails to load.

## License

Copyright © 2026 Melted Electronics. GPL-3.0-or-later: see `LICENSE`. The panels use Rack's component
graphics, loaded from your Rack installation. The fonts in `res/fonts` (Nunito, Share Tech Mono, DSEG7)
are under the SIL Open Font License; their licenses are next to them.
