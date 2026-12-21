# CHIPFLIP ESYNTH

A chiptune **synth + tracker sequencer + sampler** that runs in the terminal.
Monolithic, portable C11: one source file, libc/POSIX for the UI, optional ALSA
for sound.

## Build & run

```sh
cd "chipflip e-synth"
make
./chipflip-esynth
```

Dependencies: a C compiler and `make`. For audio, SDL2 (`libsdl2-dev`) and/or
ALSA (`libasound2-dev`) development headers. Audio backends are chosen at
runtime: SDL2 first (PulseAudio, PipeWire, JACK, ALSA, ...), then raw ALSA,
then a silent clock. Without either library the program still builds, runs
and exports WAV.

Or install it system-wide:

```sh
./install.sh                # build, install and pack the repo
./install.sh --no-install   # just build dist/*.deb and the tarball
./install.sh --no-tar       # build and install, skip the tarball
```

The TUI needs a modern terminal (developed against **kitty**). Quit with
`CTRL+Q`.

Audio tries SDL2 first, so it works with whatever sound server you run
(PulseAudio, PipeWire, JACK, plain ALSA). If SDL cannot open a device it falls
back to raw ALSA and enumerates the hardware. Useful overrides:

```sh
SDL_AUDIODRIVER=pipewire ./chipflip-esynth   # force an SDL backend
CHIPFLIP_AUDIO_DEVICE=Analog ./chipflip-esynth  # ALSA fallback device
```

## What it does

### Synth
- Signal generators: **square** (Game Boy duty cycles 12.5 / 25 / 50 / 75 %),
  **sine**, **sawtooth**, **triangle**, **Game Boy noise** (15-bit LFSR),
  **Game Boy wave channel** (32 x 4-bit wavetable) and **sampler** playback.
- Game Boy style per-instrument **volume envelope** (initial volume, up/down,
  speed), **frequency sweep**, **vibrato**, **arpeggio**, note **length**,
  octave/finetune and stereo **pan**.
- 16 built-in instruments, including pulse/wave/noise voices modelled on the
  sound driver from the *Pokemon Pinball* GB project in this folder.

### Sequencer
- 8-track capable tracker grid (5 tracks in the demo), 32-row patterns,
  multiple patterns with a play order, 140 BPM demo tune included.
- 16th-note resolution (`rows_per_beat`), per-cell note / instrument / volume,
  note-off events.
- Live editing while playing; a dedicated audio thread owns the clock.

### Sampler
- 16 sample slots. Slots 0-3 are synthesised drums (kick, snare, hat, clap).
- Load any `.wav` (8/16/24/32-bit int or float, mono/stereo) into the other
  slots; it is mixed to mono and resampled to 44.1 kHz.
- Sample instruments can be pitched across the keyboard and looped.

### Extras
- Oscilloscope + log-spaced spectrum analyser.
- Mixer with volume, mute and solo.
- Save/load songs as text (`chipflip-song.json`).
- Offline WAV export of the current song (`chipflip-export.wav`).

## Keys

Global:

| Key | Action |
| --- | --- |
| `SPACE` | play / stop |
| `F1`..`F5` | sequencer / instrument / sampler / mixer / scope |
| `CTRL+S` / `CTRL+O` | save / load `chipflip-song.json` |
| `CTRL+E` | export `chipflip-export.wav` |
| `CTRL+N` / `CTRL+D` | new / duplicate pattern |
| `CTRL+Q` / `CTRL+C` | quit |
| `CTRL+X` | panic (kill all voices) |
| `ESC` | note-off (except while typing) |

Sequencer:

| Key | Action |
| --- | --- |
| arrows / PgUp / PgDn / Home / End | move cursor |
| note keys (`z s x d c ... q 2 w 3 ...`) | write note + instrument, advance |
| `BACKSPACE` / `DELETE` | clear cell |
| `` ` `` | write note-off |
| `,` / `.` | cell volume -/+ |
| `[` / `]` | select instrument |
| `-` / `=` | octave down / up |
| `F5` / `F6` | tempo -/+ |
| `F7` / `F8` | previous / next pattern |

Instrument editor: up/down select, `TAB` focus parameters, left/right edit,
note keys preview, `F6` new, `F7` duplicate, `F8` delete.

Sampler: `up`/`down` select slot, `l` load a WAV path, `p`/`ENTER` preview.

Mixer: `up`/`down` track, `left`/`right` volume, `m` mute, `s` solo.

## Game Boy instrument port

The GB sound engine in `../pokepinball-master` (`audio/engine_*.asm`,
`macros/sound.asm`, `home/audio.asm`) is driven by the hardware registers
`NR10`-`NR52`. CHIPFLIP ESYNTH implements the same musical primitives in
software:

| GB hardware | chipflip equivalent |
| --- | --- |
| `NRx1` duty cycle (12.5/25/50/75 %) | `Instrument.duty` + square oscillator |
| `NRx2` volume envelope (initial, direction, period) | `env_initial/env_dir/env_period` |
| `NR10` frequency sweep | `sweep_period` / `sweep_amount` |
| wave RAM (`rWave_0..7`, 32 x 4-bit) | `Instrument.wave` |
| noise LFSR | 15-bit LFSR in `step_noise()` |
| sound length | `Instrument.length` (1/64 s ticks) |
| `duty_cycle_pattern`, `vibrato`, `pitch_slide` commands | duty / vibrato / sweep parameters |

Envelope ticks run at 64 Hz, the same cadence as the Game Boy frame
sequencer, so ported instrument settings behave the way the original driver
intended.

## Architecture

Everything lives in `chipflip.c`, organised top to bottom:

- **helpers / samples** - WAV decoding, resampling, built-in drum synthesis.
- **instruments / song model** - the data structures, the demo tune and the
  text song format.
- **oscillators / voices / engine** - pure DSP and the tracker clock; the
  engine has no terminal or device code.
- **audio output** - SDL2 when available (PulseAudio/PipeWire/JACK/ALSA),
  else raw ALSA, both feeding off the same engine; a silent clock thread keeps
  the sequencer moving when there is no device.
- **screen buffer / terminal** - ANSI output and `termios` raw mode.
- **views / input** - tracker, instrument editor, sampler, mixer, scope.
- **main** - wiring and the event loop.

The UI edits its own copy of the song and pushes it to the engine; status and
scope data come back through a mutex-protected snapshot. Sample buffers are
never freed while voices may reference them.

## Song format

Plain text (see `song_save` / `song_load` in `chipflip.c`). Instruments,
patterns, tracks and mixer state are saved; sample audio is not embedded,
sample slots are reloaded from WAV files at runtime.

## Packaging

Artifacts land in `dist/`:

| File | Built by |
| --- | --- |
| `chipflip-esynth_<version>_<arch>.deb` | `packaging/build-deb.sh` |
| `chipflip-esynth-<version>-repo.tar.gz` | `packaging/make-tar.sh` |

`install.sh` drives both scripts. The `.deb` installs
`/usr/bin/chipflip-esynth`, a desktop entry, a man page and documentation.
The repository tarball contains the source tree only.

## Notes / limitations

- One voice per tracker track (new notes cut the previous one), plus
  polyphonic preview voices.
- Drums are one-shot sample instruments; the noise channel is a pitched
  effect rather than a full drum kit.
- The UI uses ASCII + 16 ANSI colours to stay portable.
- Windows terminals are not supported (POSIX `termios`); everything else in
  the engine is plain C.
