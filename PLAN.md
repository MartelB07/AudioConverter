# AudioConverter — Project Plan

## Goal
A C++ command-line program that takes a video file and produces an audio file. Users run it from a terminal opened in this project folder, on Windows or macOS. Users don't install anything: no ffmpeg and no compiler.

### Decisions
- **Decoding**: small permissive decoder libraries (public domain / MIT / BSD) are copied into `third_party/` and compiled into the program. We write the container parsers ourselves, plus any codec that has no permissive library.
- **Output formats**: WAV, MP3 and M4A (AAC).
- **Distribution**: ready-to-run binaries ship in `bin/`, with `audioconv.bat` and `audioconv.sh` launchers. CI (continuous integration) builds the macOS binary.
  - The launchers were renamed from `convert.*`, because Windows already has a built-in `convert.exe` (a disk-format tool) that PowerShell would run instead.
  - The Windows `.exe` links the C++ runtime statically. The released `.exe` is built with MSVC and needs no extra files. A local MinGW build also needs `libwinpthread-1.dll` (MIT licence) next to it, because CLion's MinGW can't link this library statically.

## Status
- [x] Phase 1: Foundation (done 2026-12-13)
- [x] Phase 2: Common real-world input (done 2026-12-13). See "Phase 2 notes" below.
- [x] Phase 3: Output formats (done 2026-12-13). See "Phase 3 notes" below.
- [x] Phase 4: Wider coverage, reduced to AC-3 only (done 2026-12-14). The rest was dropped by decision; see "Phase 4 notes".
- [x] Phase 5: Release (done 2026-12-14). See "Phase 5 notes".

## How it works
The program never decodes video. To get audio out of a video it:
1. parses the container,
2. pulls out the audio stream's packets,
3. decodes those packets to PCM,
4. resamples or downmixes if needed,
5. encodes the result to WAV, MP3 or M4A.

If the source audio is already AAC and the target is M4A, the packets are copied without re-encoding. This is lossless and fast.

## Using it
```
audioconv movie.mkv                     (Windows Command Prompt; PowerShell: .\audioconv)
./audioconv.sh movie.mkv                (macOS)
audioconv movie.mp4 -f mp3 -b 192 -o song.mp3
audioconv *.mov -f m4a -o out/          (batch)
```

| Option | Meaning |
|---|---|
| `-f wav\|mp3\|m4a` | Output format (default: mp3; `-o song.m4a` also sets the format) |
| `--bits 16\|24\|32` | WAV sample format |
| `-o <file>` | Output file name |
| `-b <kbps>` | Bitrate for MP3/M4A |
| `-r <rate>` | Output sample rate |
| `-c 1\|2` | Mono or stereo |
| `--track N` | Choose which audio track to convert |
| `--info` | List the file's streams |
| `-y` | Overwrite existing files |

The program also shows a progress bar and gives a clear error message when a codec isn't supported.

The launchers detect the OS and CPU and run `bin/windows-x64/audioconv.exe` or `bin/macos-universal/audioconv`. The macOS binary is universal, so it runs on Intel and Apple Silicon Macs. If needed, `audioconv.sh` sets the executable bit and clears the macOS quarantine flag (`xattr -d com.apple.quarantine`). The program expands wildcards itself, because the Windows Command Prompt doesn't.

## Project layout
```
AudioConverter/
  PLAN.md, README.md, LICENSES/      (third-party notices)
  CMakeLists.txt                     (min version 3.20; static runtime on Windows, universal2 on macOS)
  audioconv.bat, audioconv.sh
  bin/windows-x64/audioconv.exe
  bin/macos-universal/audioconv
  src/
    main.cpp      CLI parsing, batch loop, progress
    core/         ByteReader (endian/bit reader, file I/O, 64-bit offsets), Packet, StreamInfo, PcmBuffer, errors
    demux/        Demuxer interface + probe (detects format from magic bytes, not the extension)
                  mp4.cpp (MP4/MOV/M4V/3GP), mkv.cpp (MKV/WebM, EBML), avi.cpp (RIFF AVI),
                  mpegts.cpp (TS/M2TS), mpegps.cpp (MPG/VOB), flv.cpp, ogg.cpp (OGG/OGV), wav/raw passthroughs
    decode/       Decoder interface + factory
                  aac/ (in-house AAC-LC, later HE-AAC/SBR+PS), mp3 (minimp3), flac (dr_flac),
                  vorbis (stb_vorbis), opus (libopus, BSD), pcm (all LPCM variants), ac3 (in-house), adpcm
    dsp/          resampler (windowed-sinc), channel downmix (5.1 → stereo), sample-format conversion
    encode/       wav.cpp, mp3/ (in-house MPEG-1 Layer III CBR/ABR encoder), aac/ (in-house AAC-LC encoder)
    mux/          m4a.cpp (MP4 writer: ftyp/moov/mdat, esds), adts (for debugging)
  third_party/    minimp3, dr_flac, stb_vorbis, libopus (sources committed and compiled into the exe)
  tests/          unit tests, small sample clips, golden-output checks
  .github/workflows/build.yml   builds Windows + macOS universal binaries, runs tests, uploads binaries
```

## Pipeline design
- **Demuxer**: produces a `StreamInfo` for each stream (codec ID, sample rate, channels, codec-private data such as the AAC `AudioSpecificConfig`). It then produces the `Packet`s for the chosen audio track (the first audio track by default).
- **Decoder**: turns each `Packet` into planar float PCM.
- **DSP**: resamples or downmixes only when the encoder needs it (MP3 needs 32, 44.1 or 48 kHz and at most 2 channels).
- **Encoder**: writes to the file, through a muxer for M4A.
- The whole pipeline streams, so memory use stays constant and multi-GB files work.

## Phases
1. **Foundation**
   - Restructure CMake and replace the template `main.cpp`.
   - Build the CLI, ByteReader, WAV writer and LPCM decoder.
   - Write the WAV, AVI and MP4 demuxers.
   - *Milestone:* an MP4 or MOV file with PCM audio converts to WAV.
2. **Common real-world input**
   - Write an in-house AAC-LC decoder (Huffman, inverse quantization, M/S, intensity, TNS, PNS, IMDCT, windowing).
   - Copy in minimp3, stb_vorbis and libopus. FLAC got an in-house decoder instead of dr_flac; see "Phase 2 notes".
   - Write the MKV/WebM, MPEG-TS, FLV and OGG demuxers.
   - Add fragmented MP4 (`moof`/`traf`/`trun`), which OBS and DASH downloads use. Phase 1 detects it and gives a clear error.
   - Apply MP4 edit lists (`elst`) so the encoder start-up delay gets trimmed.
   - *Milestone:* typical phone recordings, YouTube downloads and screen recordings convert to WAV.
3. **Output formats**
   - Write the MP3 encoder (polyphase filterbank, MDCT, simple psychoacoustic model, bit reservoir, CBR/ABR).
   - Write the AAC-LC encoder and M4A muxer.
   - Add the AAC → M4A copy path that skips re-encoding.
   - Add the resampler and downmix.
4. **Wider coverage**
   - Add HE-AAC (SBR/PS). Phase 2 decodes the core layer only.
   - Add an AC-3/E-AC-3 decoder (movie, DVD and Blu-ray audio).
   - Add MPEG-PS/VOB and ADPCM variants.
   - Add multi-track selection and polish batch mode.
5. **Release**
   - GitHub Actions builds both binaries, statically linked so no runtime DLLs are needed.
   - Commit the binaries into `bin/`.
   - Write the README and third-party license notices.

## Phase 2 notes (what was built, and changes from the original plan)
- **AAC-LC decoder written in-house** (`src/decode/aac/`).
  - It matches FFmpeg's decoder to about 136 dB SNR, which is identical at float precision.
  - Tested at 8–96 kHz, mono to 5.1, and with M/S, intensity stereo, TNS and short windows.
  - The ~1,200 Huffman code values were converted from Symphonia's tables (MPL-2.0, that file only) instead of being typed from the ISO spec, where one wrong value would break decoding.
- **HE-AAC (SBR/PS)** is decoded at its AAC-LC core rate, with a note to the user. Full SBR/PS is added to Phase 4.
- **FLAC decoder written in-house** instead of using dr_flac. dr_flac reads whole files, but FLAC inside MKV, MP4 and Ogg arrives one frame at a time. Our decoder is bit-exact against FFmpeg.
- **Vendored libraries:**
  - minimp3 for MP3/MP2.
  - stb_vorbis for Vorbis, fed through a small Ogg page wrapper.
  - libopus 1.4 for Opus. It's built from portable C with no SIMD, so one source tree compiles for every CPU, including macOS universal binaries. 1.4 rather than 1.5 avoids 1.5's large neural-network model files.
- **New readers:** MKV/WebM, MPEG-TS/M2TS, FLV, Ogg, fragmented MP4, and raw .aac/.mp3/.flac files.
- **Gapless trimming, matching FFmpeg exactly:** MP4 edit lists, Matroska CodecDelay/DiscardPadding, Ogg final granule, MP3 LAME header.
- **Testing:**
  - Real files made with FFmpeg were compared with FFmpeg's own decodes.
  - 21 short files and their reference decodes are committed in `tests/media/` as a regression suite that runs without FFmpeg.
  - A fuzz pass ran 108 cut-off or corrupted files: no crashes or hangs, and damaged AAC frames become silence.
- **Speed:** about 100× realtime for AAC on the development machine, so a 1-hour video takes well under a minute.

## Phase 3 notes (what was built, and changes from the original plan)
- **MP3 encoder written in-house** (`src/encode/mp3/`).
  - MPEG-1 Layer III, CBR 32–320 kb/s, 32/44.1/48 kHz, mono/stereo with per-frame M/S joint stereo.
  - Pipeline: polyphase filterbank, MDCT with alias reduction, global-gain rate loop, optimal Huffman table and region selection, bit reservoir, and a gapless Info header.
  - Long blocks only, and scalefactors aren't used for noise shaping yet. On test material its SNR is above LAME's, though LAME shapes noise perceptually; transients may pre-echo more.
  - Huffman codes and the analysis window were generated from PDMP3 (public domain) by a script that walks its decoding trees and checks they're complete and prefix-free.
  - The encoder delay (528 samples) and the MDCT scale were measured from round trips, not assumed.
- **AAC-LC encoder written in-house** (`src/encode/aac/`).
  - Long blocks with per-band M/S stereo.
  - Simple masking model: band energies spread to neighbouring bands. Allowed noise follows the masking level to the power 0.5. That exponent was chosen by measurement: 1.0 wasted bits on noise-like bands.
  - Global rate loop over the scalefactors, cheapest codebook per band, and a bit reservoir.
  - Matches FFmpeg's AAC encoder in SNR at 64–256 kb/s.
- **M4A writer** with an edit list for gapless playback and 64-bit offsets for large files.
- **AAC → M4A copy** without re-encoding: from MP4, fragmented MP4, MKV, TS/ADTS, FLV and raw .aac, carrying over the start and end trimming. The output is bit-identical, and ADTS streams with multiple blocks per frame fall back to re-encoding.
- **Resampler:** windowed-sinc with a Kaiser window and 1,024 interpolated phases, so any ratio works. It measures 84–92 dB against exact sines on common rate pairs.
- **CLI default output is now MP3** (192 kb/s stereo / 128 mono). M4A defaults to 192/96 kb/s.
- **Speed (10-minute video):** MP3 18× realtime, M4A encode 68×, AAC copy under a second.
- **Gapless tag naming:** the MP3 gapless header is signed "AudCnv" rather than imitating LAME's signature. Our own decoder reads it, but other players may show ~25 ms of extra lead-in silence.
- **Bugs found while testing:**
  - A binary-search midpoint that never ended for negative bounds (`(lo+hi)/2` rounds toward zero).
  - A missing factor 2 in the AAC forward MDCT. The spec defines the encoder MDCT as 2·Σ…, and leaving it out halved the output level.

## Phase 4 notes (decision and what was built)
- **Decision (2026-12-14):** the target users mostly convert phone videos, downloads and recordings, which use AAC, Opus or MP3. So Phase 4 was cut to **AC-3 only**: Dolby Digital is common in movie rips, DVD/Blu-ray MKVs and TV recordings.
- **Dropped:** full HE-AAC (SBR/PS), E-AC-3, MPEG-PS/VOB and ADPCM. HE-AAC still decodes at its core rate. The others give a clear "not supported" message.
- **AC-3 decoder written in-house** from the ATSC A/52 (1995) standard (`src/decode/Ac3Decoder.cpp`).
  - Covers all channel modes plus LFE, coupling, rematrixing, delta bit allocation, dither, dynamic range control and block switching.
  - The log-addition and hearing-threshold tables were generated directly from the standard's text. A hand-transcription slip in one table had desynchronised the bitstream.
  - The KBD window is computed and matches the standard's table.
- **Validation:** against the original audio, our decoder and FFmpeg's score identically in every channel mode FFmpeg's encoder can produce (1/0 to 3/2, with and without coupling), and LFE is bit-exact.
- **Not tested:** block switching (short transforms), because FFmpeg's AC-3 encoder never produces it. That path follows the standard but is unverified.

## Phase 5 notes (release)
- **GitHub Actions workflow** `.github/workflows/build.yml`:
  - Builds and runs the tests on Windows (MSVC, static runtime), macOS (universal arm64+x86_64) and Linux on every push.
  - A manually triggered option commits the release programs into `bin/windows-x64` and `bin/macos-universal`. That's how the Mac program is produced.
- **`.gitattributes`** keeps the macOS launcher's LF line endings and marks the programs and test media as binary.
- **Version 1.0.0.** The README covers download, first run on each OS (including the macOS Gatekeeper fallback) and maintenance.
- **Published on GitHub.** The programs in `bin/` are built by the workflow's "update_binaries" option.
- **Licence:** the project's own code is under the MIT licence (`LICENSE`). Third-party notices are in `LICENSES/`.

## Scope limits (stated in the README)
"Any video" realistically means the common containers and codecs listed above. The first version won't support WMV/ASF with WMA audio, DTS, TrueHD or encrypted/DRM files. These give a clear error message and can be added later as in-house decoders.

## Risks
- **Encoders are the biggest job.** The AAC and MP3 encoders are the largest hand-written parts. Start with simple implementations of acceptable quality, then tune them.
- **macOS builds need a Mac.** The Windows development machine can't build the macOS binary, so a macOS CI runner builds it.
- **Gatekeeper.** The macOS binary is unsigned, so Gatekeeper may block it. `audioconv.sh` clears the quarantine flag, and the README documents the right-click → Open fallback.

## Verification
- **Unit tests** for each component: bit reader, Huffman tables, IMDCT against reference values, CRC.
- **Golden tests**: decode sample clips and compare the PCM with reference output, passing if the SNR stays above a set threshold.
- **Round-trip tests**: encode to MP3 and M4A, decode the result with our own decoders and check the SNR. Also confirm the files play in system players (Windows Media Player, QuickTime).
- **End-to-end tests**: run `audioconv.bat` / `audioconv.sh` on sample videos (MP4, MOV, MKV, WebM, AVI, TS, FLV). Run these on both OSes in CI and locally on Windows. Check that output durations match the source within a few milliseconds.
