# AudioConverter

Pulls the audio out of a video file and saves it as an audio file. Works on Windows and macOS. You don't need to install anything: the program is already built and stored in this folder.

> **Version 1.0.** Reads almost all everyday video files (phone recordings, downloads, screen recordings, MKV/WebM, movie and TV files with Dolby Digital) and saves MP3, M4A or WAV. See [PLAN.md](PLAN.md) for how it was built.

## Getting it

Download or copy this whole folder (on GitHub: **Code → Download ZIP**, then unzip). The ready-to-run programs are in `bin/`: `bin/windows-x64` for Windows 10/11 and `bin/macos-universal` for macOS 11 or later on Intel or Apple Silicon. Keep the folder together: the launchers look for the programs there.

## Quick start

Open a terminal in this folder, then:

**Windows (Command Prompt)**
```
audioconv "C:\Videos\holiday.mp4"
```

**Windows (PowerShell)**
```
.\audioconv "C:\Videos\holiday.mp4"
```

**macOS (Terminal)**
```
./audioconv.sh ~/Movies/holiday.mp4
```
If macOS says "permission denied", run `sh audioconv.sh ~/Movies/holiday.mp4` instead. The launcher clears macOS's download quarantine flag automatically. If macOS still blocks the program, open `bin/macos-universal` in Finder, right-click `audioconv`, choose **Open**, and confirm once.

The result (`holiday.mp3`) is saved next to the video.

## More examples

```
audioconv clip.mp4 -o sound.m4a           M4A (AAC) instead; the format follows the name
audioconv clip.mp4 -f wav                  uncompressed WAV
audioconv talk.mp4 -b 96 -c 1             smaller file: 96 kb/s mono
audioconv clip.mp4 -r 44100               change the sample rate
audioconv *.mkv -o converted\             convert many files into a folder
audioconv film.mkv --track 2              use the second audio track (e.g. another language)
audioconv film.mkv -c 2                   mix surround sound down to stereo
audioconv film.mov --bits 24              24-bit WAV instead of 16-bit
audioconv --info film.mp4                 list the tracks in a file
audioconv --help                          all options
```

## What works

| | Supported |
|---|---|
| Video files | MP4, MOV, M4V, 3GP, MKV, WebM, AVI, TS/M2TS/MTS, FLV, OGV (including fragmented MP4 and interrupted MKV/TS recordings) |
| Audio files | M4A, MKA, WAV, OGG, OPUS, and raw AAC, AC-3, MP3 and FLAC |
| Audio formats inside | AAC-LC, AC-3 (Dolby Digital), MP3, MP2, Opus, Vorbis, FLAC, PCM (all bit depths), A-law/mu-law; mono to 7.1 |
| Output | MP3 (default, 192 kb/s), M4A/AAC (192 kb/s), WAV (16/24-bit, 32-bit float) |

**Good to know:**
- **AAC into M4A is copied, not re-encoded**, when you don't ask for a different bitrate, rate or channel count. Most phone and web videos have AAC audio, so `-f m4a` is usually the fastest option, with no quality loss at all.
- **MP3 and M4A are mono or stereo.** Surround audio is mixed down to stereo, with a note. Use `-f wav` to keep every channel.
- **Sample rates.** MP3 files use 32, 44.1 or 48 kHz and M4A files 8–48 kHz. Other source rates are converted automatically with a high-quality resampler, with a note.
- **Gapless output.** When reading, silence that encoders add at the start or end is trimmed, where the file records how much (MP4 edit lists, Matroska codec delay and padding, Ogg granule positions, MP3 LAME headers). Our own M4A files record their exact length in the standard way, which every player understands. Our MP3 files record it in an Info header that this program reads. Some other players ignore it, because it isn't signed by LAME, and show about 25 ms of extra silence at the start.
- **HE-AAC** (some low-bitrate streams and radio recordings) is decoded at its core quality: the sound is correct but lacks the top treble, and HE-AAC v2 comes out in mono. The program prints a note when this happens.
- **Dolby Digital (AC-3)** applies the stream's dynamic range control, as most players do by default.
- **Damaged files.** If audio frames are damaged, they're replaced with silence and you get a note. Cut-off files convert up to the point where they end.
- **Not supported:** E-AC-3 (Dolby Digital Plus), DTS, Dolby TrueHD, WMV/WMA, RealMedia, DVD/MPG program streams, and DRM-protected or encrypted files. These get a clear message.
- A conversion that fails never leaves a half-written file behind.

## For developers

The project builds with CMake and any C++20 compiler (CLion's bundled MinGW works).

```
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release
build-release/audioconv_tests                 # run the tests
cmake --build build-release --target dist     # copy the program into bin/<platform>/
```

- **Tests.** There are 22 tests, including a comparison of 21 real-world files, encoder round trips (exact gapless length and a minimum SNR), resampler accuracy and the bit-identical AAC copy. The unit tests build their own small MOV, MP4, AVI, MKV and WAV files, so they need no tools.
- **Regression media.** `tests/media/` holds 21 short real-world files made with FFmpeg, plus FFmpeg's own decodes of them in `tests/media/ref/`. The tests check that our output has exactly the same length, sample rate and channel layout as FFmpeg's, and matches it to within the precision of the 16-bit reference files.
- **Comparing against a reference.** `audioconv_tests --compare <media> <reference.wav>` reports the length difference, time offset and per-channel signal-to-noise ratio between our decode and a reference decode.
- **Windows runtime DLL.** The `.exe` in `bin/` is built by GitHub Actions with MSVC and needs no extra DLLs. If you build with MinGW instead, `dist` also copies `libwinpthread-1.dll` (MIT licence) next to the `.exe`, which that build needs.
- **Automatic builds (GitHub Actions, `.github/workflows/build.yml`).** Every push builds and tests the project on Windows, macOS (universal binary) and Linux. To refresh the programs in `bin/`, open the **Actions** tab, choose the **build** workflow, click **Run workflow** and tick **update_binaries**. The workflow then builds release programs and commits them into `bin/windows-x64` and `bin/macos-universal`. This is how the Mac program gets built, because it can't be built on Windows.

**Code layout:**
- `src/core`: file and bit readers, shared types.
- `src/demux`: one reader per container.
- `src/decode`: codecs. The AAC (`src/decode/aac`), AC-3 and FLAC decoders are our own code.
- `src/dsp`: FFT, MDCT/IMDCT, the resampler and channel mixing.
- `src/encode`: the WAV writer, plus the MP3 (`mp3/`) and AAC (`aac/`) encoders, which are our own code.
- `src/mux`: the M4A (MP4) writer.
- `src/app`: the conversion pipeline.
- `src/main.cpp`: the command line.

## Licence

AudioConverter's own code is under the [MIT licence](LICENSE). The third-party parts below keep their own licences.

**Third-party code** is compiled in from `third_party/`. Licence texts are in `LICENSES/`.
- libopus 1.4 (BSD), for Opus.
- minimp3 (CC0), for MP3/MP2.
- stb_vorbis (MIT or public domain), for Vorbis.
- The AAC Huffman code tables in `src/decode/aac/AacHuffmanTables.cpp` were converted from Symphonia and are under MPL-2.0. That licence covers that file only.
- The MP3 encoder's tables in `src/encode/mp3/Mp3Tables.cpp` were generated from PDMP3 (public domain).
