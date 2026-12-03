# Node A — Audio Wiring and Hardware Test Guide

How to wire the 4-speaker audio subsystem onto the rig documented in
[`WIRING.md`](WIRING.md), and how to bring it up and debug it.

Pins in this guide match `main_board_A/Audio_Config.h` and `main_board_A/Config.h`.

---

## 1. Audio pins (as coded)

| Signal | GPIO | Goes to |
| --- | --- | --- |
| I2S BCLK | GPIO 1 | all four MAX98357A `BCLK` |
| I2S LRC / WS | GPIO 2 | all four MAX98357A `LRC` |
| I2S DIN | GPIO 3 | all four MAX98357A `DIN` |
| Amp `VIN` | 5 V rail | all four MAX98357A `VIN` |
| Amp `GND` | common GND | same ground as the ESP32 |

These are plain I/O with no strapping roles. They intentionally avoid:

- GPIO 8 / 9 — BOOT button and onboard RGB LED
- GPIO 12 / 13 — native USB
- GPIO 16 / 17 — UART0, which `Serial` uses for logs
- GPIO 18–21 / 22 / 23 — ultrasonics and I2C (see `WIRING.md`)

The three signal lines are bussed **in parallel** to all four amplifiers:

```
GPIO1 (BCLK) ──┬──────┬──────┬──────┬──►  BCLK on all 4 amps
GPIO2 (LRC)  ──┼──────┼──────┼──────┼──►  LRC  on all 4 amps
GPIO3 (DIN)  ──┼──────┼──────┼──────┼──►  DIN  on all 4 amps
               │      │      │      │
            AMP_FL  AMP_FR  AMP_RL  AMP_RR
```

On generic MAX98357A clones, `BCLK` is sometimes labeled `RCLK`.

> **"The C6 has only one I2S — how do 4 speakers work?"**
> One I2S controller is enough because the firmware runs it in **TDM mode**:
> an 8-slot frame with slots 0–3 active. The ESP32-C6 datasheet lists TDM
> support explicitly. Each amplifier is strapped (below) to listen to exactly
> one slot, so four MAX98357A share one 3-wire bus.

## 2. TDM frame layout and slot strapping

The MAX98357A always works with an **8-slot** frame: the datasheet states
*"there must be 128 (16-bit mode) or 256 (32-bit mode) BCLK cycles per frame"*
and the part picks one of those 8 slots with its `SD_MODE`/`GAIN` straps. So the
firmware always clocks out 8 slots of 16 bit at 32 kHz (BCLK = 4.096 MHz):

```
frame:  | sync |  slot0 |  slot1 |  slot2 |  slot3 |  slot4..7 |
        | 1BCLK|  FL    |  FR    |  RL    |  RR    |  zeros   |
        |<------------ 128 BCLK total ----------------------->|
```

In TDM mode the MAX98357A gain is fixed at 12 dB and the `GAIN` pin is
repurposed for slot selection (datasheet Table 7, with `SD_MODE = VDD`):

| Amp | TDM slot | `SD` pin | `GAIN` pin | Speaker |
| --- | --- | --- | --- | --- |
| Front-left | 0 | → 5 V rail | → **GND** | speaker 1 |
| Front-right | 1 | → 5 V rail | → **5 V rail** (straight wire) | speaker 2 |
| Rear-left | 2 | → 5 V rail | → **leave unconnected** | speaker 3 |
| Rear-right | 3 | → 5 V rail | → **100 kΩ resistor to 5 V rail** | speaker 4 |

Per-amplifier wiring:

```
MAX98357A          ESP32 / power
VIN   ──────────►  5 V rail (from power bank)
GND   ──────────►  common GND (same ground as ESP32)
BCLK  ◄──────────  GPIO 1 (shared)
LRC   ◄──────────  GPIO 2 (shared)
DIN   ◄──────────  GPIO 3 (shared)
SD    ──────────►  5 V rail (low = shutdown — tie it, don't leave it to clone quirks)
GAIN  ──────────►  per table above
OUT+  ──────────►  speaker +
OUT−  ──────────►  speaker −
```

Notes:

- Speakers are 4–8 Ω, wired to `OUT+`/`OUT−` directly (Class-D, no coupling
  cap). Never connect one amp's `OUT+` to another amp.
- ESP32 outputs 3.3 V logic on BCLK/LRC/DIN; the MAX98357A accepts that. Only
  the `SD`/`GAIN` straps go to the amp's own 5 V rail.
- Add one bulk capacitor (470–1000 µF) across the 5 V rail near the amps.
  Four Class-D amps switching together can brown out the ESP32 otherwise.
- Star-ground everything: ESP32 GND, all four amp GNDs, and sensor GNDs meet
  at one point near the power-bank input.
- Power budget: each amp draws up to ~0.6 A at full blast into 4 Ω. The 5 V
  rail should handle at least 2 A.

## 3. Bring-up procedure

1. **Boot log (115200 baud).** `spatialInit()` prints a pass/fail line per
   sensor — this validates the rig from `WIRING.md` again before audio starts.
2. **Speaker/slot self test.** `GSE_AUDIO_SELF_TEST` is `1` in `Config.h`, so
   the firmware runs `audioSelfTest()` at boot:

   - **Phase 1** — one channel at a time, each with its own pitch:
     FL 440 Hz, FR 660 Hz, RL 880 Hz, RR 1320 Hz (1 s each).
   - **Phase 2** — all four channels at once, one pitch per channel.

   Read the result:

   | What you hear | Meaning |
   | --- | --- |
   | Each speaker plays exactly one pitch | TDM works; routing is correct |
   | Both speakers play the *same* single pitch | both amplifiers are strapped to the same TDM slot |
   | Both speakers play a pitch, but the wrong one | the slot straps do not match the wiring diagram |
   | Every speaker plays the whole chord | the amplifiers are **not** in TDM mode (see below) |
   | Distorted / crackly | bit alignment: try `AUDIO_TDM_BIT_SHIFT` 0 instead of 1 |

3. **Sonification sanity.** Wave a hand ~30 cm in front of each sector: zone
   tones (C4–A4) should pan to that side, rise in pitch and repeat faster as
   you move closer.
4. **Fail-safe cue.** Disconnect one VL53L1X; after the 3 s boot grace you
   get the 196 Hz degraded pulse every 4 s. Reconnect to clear it.
5. **Bench tip:** with sensors unplugged mid-test, set `REQUIRED_SENSOR_MASK`
   to `0` in `Config.h` so the fault cue doesn't mask what you're listening
   to; restore it for full-rig tests.

### If every speaker plays the whole chord

That symptom means the amplifiers fell back to standard I2S decoding instead
of selecting a TDM slot. The MAX98357A only enters TDM mode when it sees the
short (1 BCLK) frame-sync pulse **and** `SD_MODE` is at VDD. Check, in order:

1. `SD` on **every** amplifier board is tied to the 5 V rail (5 V on the pin,
   measured with a multimeter). A board with `SD` at GND is shut down; a board
   with `SD` floating or pulled down decodes the stream as plain I2S and you
   hear the whole frame on every speaker.
2. The `GAIN` strap on each board matches the table in §2 (GND / 5 V /
   floating / 100 kΩ to 5 V for slots 0…3). Measure it too — a floating
   `GAIN` on a breakout is normally **slot 2**, not slot 0.
3. BCLK/LRC/DIN really reach all four boards (a long daisy chain can starve
   the last one).
4. Firmware knobs in `Audio_Config.h` if the frame shape is the suspect:
   - `AUDIO_TDM_TOTAL_SLOTS` — **keep at 8.** The MAX98357A only recognises a
     128 BCLK (16-bit) or 256 BCLK (32-bit) frame, so a 4-slot frame makes the
     part fall back to I2S decoding.
   - `AUDIO_TDM_BIT_SHIFT` — 1 = data starts one BCLK after the sync edge
     (Philips-style). Try `0` if the output is distorted.
   - `AUDIO_TDM_WS_WIDTH` — 1 = 1 BCLK sync pulse. Do not change this; the
     MAX98357A needs the short pulse to detect TDM.
   - The number of samples the DMA buffer holds per frame must equal the slot
     count. `Audio_Task.cpp` pads the 4-channel mix out to 8 samples per frame
     for exactly this reason; if the buffer is shorter than the frame, the
     samples are consumed at the wrong rate and every slot carries a rotating
     mix of all channels (sounds like "every speaker plays every sound").

## 4. Troubleshooting

| Symptom | Likely cause |
| --- | --- |
| Sensor reports OFFLINE | wrong mux channel, LPn/XSHUT floating, bus conflict — see `WIRING.md` §7 |
| Every speaker plays every sound | amplifiers are not in TDM mode — check `SD` at 5 V and the `GAIN` strap (§3) |
| Both speakers play the same pitch | both amplifiers are on the same TDM slot (identical `GAIN` strap) |
| All amps play the same slot | `GAIN` strapping identical on all four boards |
| No amp plays | `SD` not high (shutdown), or BCLK/LRC/DIN swapped on one board |
| One amp silent, others fine | its `GAIN` strap picks a slot the firmware doesn't send, or `DIN` broken on that board |
| ESP32 resets when tones start | 5 V rail sagging — add the bulk cap, use a stronger source |
| Buzz/crackle on all speakers | common ground missing between amp GNDs and ESP32 GND |
| Clicks between notes | check `GAIN` strap isn't marginal (e.g. 100 kΩ leg drifting) |
