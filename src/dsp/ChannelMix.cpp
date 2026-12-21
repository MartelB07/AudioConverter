#include "dsp/ChannelMix.h"

#include <vector>

namespace ac {

namespace {

// Left/right weight of each WAV speaker position. LFE is dropped (standard practice);
// centre and surround channels are mixed at -3 dB.
void speakerWeights(uint32_t bit, float& l, float& r) {
    const float k = 0.7071f;
    switch (bit) {
        case kSpkFL: l = 1; r = 0; break;
        case kSpkFR: l = 0; r = 1; break;
        case kSpkFC: l = k; r = k; break;
        case kSpkLFE: l = 0; r = 0; break;
        case kSpkBL: case kSpkSL: l = k; r = 0; break;
        case kSpkBR: case kSpkSR: l = 0; r = k; break;
        case kSpkFLC: l = 1; r = 0; break;
        case kSpkFRC: l = 0; r = 1; break;
        case kSpkBC: l = 0.5f; r = 0.5f; break;
        default: {  // top / other positions: left-ish bits are 12, 15; right-ish 14, 17
            if (bit == 0x1000 || bit == 0x8000) { l = k; r = 0; }
            else if (bit == 0x4000 || bit == 0x20000) { l = 0; r = k; }
            else { l = 0.5f; r = 0.5f; }
            break;
        }
    }
}

void stereoWeights(int ch, uint32_t mask, std::vector<float>& wl, std::vector<float>& wr) {
    wl.assign(size_t(ch), 0.0f);
    wr.assign(size_t(ch), 0.0f);
    if (mask == 0) mask = defaultChannelMask(ch);
    int c = 0;
    for (uint32_t bit = 1; bit && c < ch; bit <<= 1) {
        if (!(mask & bit)) continue;
        speakerWeights(bit, wl[size_t(c)], wr[size_t(c)]);
        ++c;
    }
    for (; c < ch; ++c) {  // channels beyond the mask (or no known layout): spread evenly
        wl[size_t(c)] = 0.5f;
        wr[size_t(c)] = 0.5f;
    }
    // Normalise so a full-scale signal on every channel cannot clip.
    float sl = 0, sr = 0;
    for (int i = 0; i < ch; ++i) {
        sl += wl[size_t(i)];
        sr += wr[size_t(i)];
    }
    for (int i = 0; i < ch; ++i) {
        if (sl > 1) wl[size_t(i)] /= sl;
        if (sr > 1) wr[size_t(i)] /= sr;
    }
}

}  // namespace

void remixChannels(const AudioBuffer& in, int outChannels, AudioBuffer& out) {
    const int ic = in.channels;
    const size_t frames = in.frames();
    out.sampleRate = in.sampleRate;
    out.channels = uint16_t(outChannels);
    out.channelMask = 0;

    if (ic == outChannels) {
        out.samples = in.samples;
        out.channelMask = in.channelMask;
        return;
    }
    if (outChannels != 1 && outChannels != 2) throw Error("can only convert audio to 1 or 2 channels");

    out.samples.resize(frames * size_t(outChannels));
    const float* s = in.samples.data();
    float* o = out.samples.data();

    if (ic == 1) {  // mono -> stereo
        for (size_t f = 0; f < frames; ++f) o[2 * f] = o[2 * f + 1] = s[f];
        return;
    }
    if (ic == 2) {  // stereo -> mono
        for (size_t f = 0; f < frames; ++f) o[f] = 0.5f * (s[2 * f] + s[2 * f + 1]);
        return;
    }

    std::vector<float> wl, wr;
    stereoWeights(ic, in.channelMask, wl, wr);
    for (size_t f = 0; f < frames; ++f) {
        const float* fr = s + f * size_t(ic);
        float l = 0, r = 0;
        for (int c = 0; c < ic; ++c) {
            l += wl[size_t(c)] * fr[c];
            r += wr[size_t(c)] * fr[c];
        }
        if (outChannels == 2) {
            o[2 * f] = l;
            o[2 * f + 1] = r;
        } else {
            o[f] = 0.5f * (l + r);
        }
    }
}

}  // namespace ac
