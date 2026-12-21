// audioconv — extract the audio from a video file and save it as an audio file.
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "app/Converter.h"
#include "core/Path.h"
#include "core/Types.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
// clang-format off
#include <windows.h>  // must precede shellapi.h
#include <shellapi.h>
#include <io.h>
// clang-format on
#else
#include <unistd.h>
#endif

#ifndef AUDIOCONV_VERSION
#define AUDIOCONV_VERSION "dev"
#endif

namespace fs = std::filesystem;
using namespace ac;

namespace {

const char* kUsage = R"(audioconv - extract the audio from a video file

Usage:
  audioconv [options] <input> [more inputs...]

Examples:
  audioconv movie.mov                     -> movie.mp3 next to the input
  audioconv clip.mp4 -o sound.m4a         -> M4A (AAC); format taken from the name
  audioconv film.mkv -f wav               -> uncompressed WAV
  audioconv talk.mp4 -b 96 -c 1           -> small mono MP3
  audioconv *.mov -o converted/           -> one file per input in converted/
  audioconv --info movie.mp4              -> list the file's tracks

Options:
  -f, --format <mp3|m4a|wav>  Output format (default: mp3, or taken from -o's extension)
  -o, --output <file|folder>  Output file, or folder for the results
  -b, --bitrate <kbps>        MP3/M4A bitrate (default 192 for stereo, 128/96 for mono)
  -r, --rate <hz>             Output sample rate (default: same as source)
  -c, --channels <1|2>        Mix down to mono (1) or stereo (2)
      --bits <16|24|32>       WAV sample format: 16-bit, 24-bit or 32-bit float (default 16)
      --track <n>             Which audio track to convert (default 1)
      --info                  Show the file's tracks instead of converting
  -y, --overwrite             Replace output files that already exist
  -q, --quiet                 Only print errors
  -h, --help                  Show this help
  -v, --version               Show the version

Input files:   MP4, MOV, M4V, 3GP, MKV, WebM, AVI, TS/M2TS/MTS, FLV, OGG/OGV/OPUS,
               WAV, and raw AAC, MP3 and FLAC files.
Audio codecs:  AAC (HE-AAC at its core rate), MP3/MP2, Opus, Vorbis, FLAC, PCM.
Output:        MP3, M4A (AAC) and WAV. AAC audio going to M4A is copied without
               re-encoding (no quality loss) unless -b, -r or -c asks for a change.
Coming next:   AC-3, E-AC-3, full HE-AAC, MPG/VOB (Phase 4).
)";

std::vector<std::string> getArgs(int argc, char** argv) {
    std::vector<std::string> args;
#ifdef _WIN32
    // argv on Windows uses the ANSI code page; fetch the UTF-16 command line so any file name works.
    (void)argc;
    (void)argv;
    int n = 0;
    LPWSTR* w = CommandLineToArgvW(GetCommandLineW(), &n);
    if (w) {
        for (int i = 1; i < n; ++i) {
            int len = WideCharToMultiByte(CP_UTF8, 0, w[i], -1, nullptr, 0, nullptr, nullptr);
            std::string s(size_t(len > 0 ? len - 1 : 0), '\0');
            if (len > 1) WideCharToMultiByte(CP_UTF8, 0, w[i], -1, s.data(), len, nullptr, nullptr);
            args.push_back(s);
        }
        LocalFree(w);
        return args;
    }
#endif
    for (int i = 1; i < argc; ++i) args.emplace_back(argv[i]);
    return args;
}

bool stderrIsTerminal() {
#ifdef _WIN32
    return _isatty(_fileno(stderr)) != 0;
#else
    return isatty(fileno(stderr)) != 0;
#endif
}

std::string lower(std::string s) {
    for (char& c : s) c = char(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool globMatch(const std::string& pattern, const std::string& name) {
#ifdef _WIN32
    const std::string p = lower(pattern), n = lower(name);
#else
    const std::string& p = pattern;
    const std::string& n = name;
#endif
    size_t pi = 0, ni = 0, star = std::string::npos, mark = 0;
    while (ni < n.size()) {
        if (pi < p.size() && (p[pi] == '?' || p[pi] == n[ni])) {
            ++pi;
            ++ni;
        } else if (pi < p.size() && p[pi] == '*') {
            star = pi++;
            mark = ni;
        } else if (star != std::string::npos) {
            pi = star + 1;
            ni = ++mark;
        } else {
            return false;
        }
    }
    while (pi < p.size() && p[pi] == '*') ++pi;
    return pi == p.size();
}

// The Windows command prompt does not expand wildcards, so do it here.
std::vector<fs::path> expandInputs(const std::vector<std::string>& inputs, bool& anyMissingPattern) {
    std::vector<fs::path> out;
    anyMissingPattern = false;
    for (const auto& arg : inputs) {
        fs::path p = pathFromUtf8(arg);
        std::error_code ec;
        bool wild = arg.find_first_of("*?") != std::string::npos;
        if (!wild || fs::exists(p, ec)) {
            out.push_back(p);
            continue;
        }
        fs::path dir = p.parent_path().empty() ? fs::path(".") : p.parent_path();
        std::string pattern = pathToUtf8(p.filename());
        std::vector<fs::path> matches;
        for (const auto& e : fs::directory_iterator(dir, ec)) {
            if (!e.is_regular_file(ec)) continue;
            if (globMatch(pattern, pathToUtf8(e.path().filename())))
                matches.push_back(p.parent_path().empty() ? e.path().filename() : e.path());
        }
        if (matches.empty()) {
            std::fprintf(stderr, "audioconv: no files match '%s'\n", arg.c_str());
            anyMissingPattern = true;
        }
        std::sort(matches.begin(), matches.end());
        out.insert(out.end(), matches.begin(), matches.end());
    }
    return out;
}

void drawProgress(double p) {
    const int width = 30;
    int filled = std::clamp(int(p * width + 0.5), 0, width);
    std::string bar(size_t(filled), '#');
    bar.append(size_t(width - filled), '.');
    std::fprintf(stderr, "\r  [%s] %3d%%", bar.c_str(), std::clamp(int(p * 100), 0, 100));
    std::fflush(stderr);
}

std::string humanSize(uint64_t bytes) {
    char buf[32];
    if (bytes >= 1024ull * 1024 * 1024) std::snprintf(buf, sizeof buf, "%.2f GB", bytes / (1024.0 * 1024 * 1024));
    else if (bytes >= 1024 * 1024) std::snprintf(buf, sizeof buf, "%.1f MB", bytes / (1024.0 * 1024));
    else std::snprintf(buf, sizeof buf, "%.0f KB", bytes / 1024.0);
    return buf;
}

std::string clock(double sec) {
    long s = long(sec + 0.5);
    char buf[32];
    if (sec < 60) std::snprintf(buf, sizeof buf, "%.1f s", sec);
    else if (s >= 3600) std::snprintf(buf, sizeof buf, "%ld:%02ld:%02ld", s / 3600, (s / 60) % 60, s % 60);
    else std::snprintf(buf, sizeof buf, "%ld:%02ld", s / 60, s % 60);
    return buf;
}

bool samePath(const fs::path& a, const fs::path& b) {
    std::error_code ec;
    if (fs::exists(a, ec) && fs::exists(b, ec)) return fs::equivalent(a, b, ec);
    return fs::weakly_canonical(a, ec) == fs::weakly_canonical(b, ec);
}

struct UsageError : Error {
    using Error::Error;
};

int parseNumber(const std::string& v, const std::string& opt) {
    try {
        size_t used = 0;
        int n = std::stoi(v, &used);
        if (used == v.size()) return n;
    } catch (...) {
    }
    throw UsageError(opt + " expects a number, got '" + v + "'");
}

int run(const std::vector<std::string>& args) {
    ConvertOptions opt;
    opt.format = OutputFormat::Mp3;  // the command line's default output format
    bool formatGiven = false, overwrite = false, quiet = false, info = false;
    std::string output;
    std::vector<std::string> inputs;

    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto value = [&]() -> std::string {
            if (i + 1 >= args.size()) throw UsageError(a + " needs a value");
            return args[++i];
        };
        if (a == "--") {
            inputs.insert(inputs.end(), args.begin() + long(i) + 1, args.end());
            break;
        } else if (a == "-h" || a == "--help" || a == "/?") {
            std::fputs(kUsage, stdout);
            return 0;
        } else if (a == "-v" || a == "--version") {
            std::printf("audioconv %s\n", AUDIOCONV_VERSION);
            return 0;
        } else if (a == "-f" || a == "--format") {
            std::string v = value();
            if (!parseOutputFormat(v, opt.format)) throw UsageError("unknown format '" + v + "' (use wav, mp3 or m4a)");
            formatGiven = true;
        } else if (a == "-o" || a == "--output") {
            output = value();
        } else if (a == "-b" || a == "--bitrate") {
            opt.bitrateKbps = parseNumber(value(), a);
        } else if (a == "-r" || a == "--rate") {
            opt.sampleRate = parseNumber(value(), a);
        } else if (a == "-c" || a == "--channels") {
            opt.channels = parseNumber(value(), a);
        } else if (a == "--bits") {
            opt.wavBits = parseNumber(value(), a);
        } else if (a == "--track") {
            opt.track = parseNumber(value(), a);
            if (opt.track < 1) throw UsageError("--track starts at 1");
        } else if (a == "--info") {
            info = true;
        } else if (a == "-y" || a == "--overwrite") {
            overwrite = true;
        } else if (a == "-q" || a == "--quiet") {
            quiet = true;
        } else if (a.size() > 1 && a[0] == '-') {
            throw UsageError("unknown option '" + a + "' (see audioconv --help)");
        } else {
            inputs.push_back(a);
        }
    }

    if (inputs.empty()) {
        std::fputs(kUsage, stdout);
        return 2;
    }

    bool missingPattern = false;
    std::vector<fs::path> files = expandInputs(inputs, missingPattern);
    if (files.empty()) return 1;

    if (info) {
        int failures = 0;
        for (size_t i = 0; i < files.size(); ++i) {
            if (i) std::printf("\n");
            try {
                std::fputs(describeFile(files[i]).c_str(), stdout);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "audioconv: %s: %s\n", pathToUtf8(files[i]).c_str(), e.what());
                ++failures;
            }
        }
        return failures || missingPattern ? 1 : 0;
    }

    // Work out where results go.
    fs::path outPath = pathFromUtf8(output);
    std::error_code ec;
    bool outIsDir = !output.empty() &&
                    (fs::is_directory(outPath, ec) || output.back() == '/' || output.back() == '\\' || files.size() > 1);
    if (!output.empty() && !outIsDir && !formatGiven && outPath.has_extension()) {
        if (!parseOutputFormat(pathToUtf8(outPath.extension()), opt.format))
            throw UsageError("can't tell the output format from '" + output + "'; add -f wav, -f mp3 or -f m4a");
    }
    validateOptions(opt);
    if (outIsDir && !fs::exists(outPath, ec)) {
        fs::create_directories(outPath, ec);
        if (ec) throw Error("cannot create folder '" + output + "': " + ec.message());
    }

    const bool showProgress = !quiet && stderrIsTerminal();
    int failures = missingPattern ? 1 : 0;
    int converted = 0;

    for (const fs::path& in : files) {
        fs::path out;
        if (output.empty()) out = in.parent_path() / in.stem();
        else if (outIsDir) out = outPath / in.stem();
        else out = outPath;
        if (output.empty() || outIsDir || !out.has_extension()) out += formatExtension(opt.format);

        std::string inName = pathToUtf8(in), outName = pathToUtf8(out);
        try {
            if (!fs::is_regular_file(in, ec)) throw Error(fs::exists(in, ec) ? "is not a file" : "file not found");
            if (samePath(in, out))
                throw Error("the output would replace the input file; choose another name with -o");
            if (!overwrite && fs::exists(out, ec))
                throw Error("'" + outName + "' already exists (use -y to replace it)");

            if (!quiet) std::printf("%s -> %s\n", inName.c_str(), outName.c_str());
            std::fflush(stdout);
            std::function<void(double)> progress;
            if (showProgress) progress = drawProgress;

            ConvertResult r = convertFile(in, out, opt, progress);

            if (showProgress) std::fprintf(stderr, "\r%60s\r", "");
            if (!quiet) {
                uint64_t size = fs::file_size(out, ec);
                std::string detail;
                if (r.copied) detail = ", AAC copied without re-encoding";
                else if (r.bitrateKbps) detail = ", " + std::to_string(r.bitrateKbps) + " kb/s";
                std::printf("  done: %s of audio, %u Hz, %s%s, %s\n", clock(r.seconds()).c_str(), r.sampleRate,
                            r.channels == 1 ? "mono" : r.channels == 2 ? "stereo" : (std::to_string(r.channels) + " ch").c_str(),
                            detail.c_str(), humanSize(size).c_str());
            }
            ++converted;
            std::fflush(stdout);  // keep notes (stderr) after the "done" line
            for (const auto& w : r.warnings) std::fprintf(stderr, "  note: %s\n", w.c_str());
            if (r.truncated)
                std::fprintf(stderr,
                             "  warning: %s seems to be cut short; the output has all the audio that could be read.\n",
                             inName.c_str());
        } catch (const std::exception& e) {
            if (showProgress) std::fprintf(stderr, "\r%60s\r", "");
            std::fprintf(stderr, "audioconv: %s: %s\n", inName.c_str(), e.what());
            ++failures;
        }
    }
    if (files.size() > 1 && !quiet) std::printf("%d of %zu files converted.\n", converted, files.size());
    return failures ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    try {
        return run(getArgs(argc, argv));
    } catch (const UsageError& e) {
        std::fprintf(stderr, "audioconv: %s\n", e.what());
        return 2;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "audioconv: %s\n", e.what());
        return 1;
    }
}
