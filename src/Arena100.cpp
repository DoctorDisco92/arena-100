// Arena 100 - an early-80s headphone-amp style guitar/keys processor for MPC.
// Original DSP inspired by the general behaviour of the Rockman X100:
// compressor -> voiced EQ -> clipping -> bucket-brigade style chorus -> echo.
// Not a circuit model, and not affiliated with or endorsed by any brand.
#include "mpc_plugin.h"
#include "dsp/biquad.h"
#include "dsp/delay_line.h"
#include <cmath>

using mpc::dsp::Biquad;
using mpc::dsp::BiquadCoeffs;

namespace {
enum { kVolume = 0, kMode, kInput, kChorus, kEcho, kTime };
enum { kCln1 = 0, kCln2, kEdge, kDist };
constexpr int kOs = 4;                  // oversampling for the clipper
constexpr float kTwoPi = 6.2831853f;

inline float dbToGain(float db) { return std::pow(10.0f, db / 20.0f); }
// LED-like knee: fairly clean until close to the limit, then flattens hard.
inline float clip(float x) { const float x2 = x * x; return x / std::sqrt(std::sqrt(1.0f + x2 * x2)); }

struct Channel {
    Biquad hp, eq1, eq2, lp1, lp2, up1, up2, dn1, dn2, bbdIn, bbdOut, echoLp, echoHp;
    mpc::dsp::DelayLine chorus, echo;
    float last = 0.0f;
    void reset() {
        for (Biquad* b : {&hp,&eq1,&eq2,&lp1,&lp2,&up1,&up2,&dn1,&dn2,&bbdIn,&bbdOut,&echoLp,&echoHp}) b->reset();
        chorus.reset(); echo.reset(); last = 0.0f;
    }
};
} // namespace

class Arena100 : public mpc::Plugin
{
public:
    Arena100() : mpc::Plugin(makeInfo())
    {
        addParam(mpc::floatParam ("volume", "Volume", -24.0f, 12.0f, 0.0f, "dB", 1));
        addParam(mpc::choiceParam("mode",   "Mode",   {"CLN1", "CLN2", "EDGE", "DIST"}, 1));
        addParam(mpc::floatParam ("input",  "Input",  -12.0f, 24.0f, 6.0f, "dB", 1));
        addParam(mpc::floatParam ("chorus", "Chorus", 0.0f, 100.0f, 60.0f, "%", 0));
        addParam(mpc::floatParam ("echo",   "Echo",   0.0f, 100.0f, 20.0f, "%", 0));
        addParam(mpc::logParam   ("time",   "Time",   60.0f, 600.0f, 320.0f, "ms", 0));
        //                  volume mode input chorus echo time
        addProgram("Arena Clean",  {0.0f, 1.0f,  6.0f, 70.0f, 20.0f, 320.0f});
        addProgram("Punch Clean",  {0.0f, 0.0f,  6.0f, 40.0f,  0.0f, 320.0f});
        addProgram("Edge Crunch",  {0.0f, 2.0f,  8.0f, 50.0f, 15.0f, 280.0f});
        addProgram("Stadium Lead", {0.0f, 3.0f, 12.0f, 60.0f, 35.0f, 380.0f});
    }

    void prepare(double sampleRate, int) override
    {
        sr_ = (float)sampleRate;
        for (Channel& c : ch_) {
            c.chorus.prepare((int)(sr_ * 0.02f) + 4);
            c.echo.prepare((int)(sr_ * 0.65f) + 4);
        }
        reset();
    }

    void reset() override
    {
        for (Channel& c : ch_) c.reset();
        env_ = 0.0f; phase_ = 0.0f;
        mode_ = -1;
        vol_ = dbToGain(get(kVolume));
        in_ = dbToGain(get(kInput));
        chorus_ = get(kChorus) * 0.01f;
        echo_ = get(kEcho) * 0.01f;
        time_ = get(kTime) * 0.001f * sr_;
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int mode = mpc::clamp(getInt(kMode), 0, 3);
        if (mode != mode_) setVoicing(mode);
        const bool dirty = mode >= kEdge;

        const float tVol = dbToGain(get(kVolume)), tIn = dbToGain(get(kInput));
        const float tChorus = get(kChorus) * 0.01f, tEcho = get(kEcho) * 0.01f;
        const float tTime = get(kTime) * 0.001f * sr_;

        // Compressor: slow release on the clean modes, fast on the dirty ones.
        const float atk = 1.0f - std::exp(-1.0f / (0.004f * sr_));
        const float rel = 1.0f - std::exp(-1.0f / ((dirty ? 0.07f : 0.45f) * sr_));
        const float threshold = dbToGain(-30.0f);
        const float makeup = dbToGain(16.0f);
        const float drive = mode == kEdge ? 5.0f : 28.0f;
        const float level = mode == kEdge ? 0.19f : (mode == kDist ? 0.145f : 1.0f);

        for (int i = 0; i < ctx.numFrames; ++i)
        {
            vol_ += 0.002f * (tVol - vol_);
            in_ += 0.002f * (tIn - in_);
            chorus_ += 0.002f * (tChorus - chorus_);
            echo_ += 0.002f * (tEcho - echo_);
            time_ += 0.0002f * (tTime - time_);

            const float inL = ctx.inputs[0][i];
            const float inR = ctx.numInputs > 1 ? ctx.inputs[1][i] : inL;
            float x[2] = { ch_[0].hp.process(inL * in_), ch_[1].hp.process(inR * in_) };

            // Stereo-linked detector, 8:1 above threshold.
            const float peak = std::fmax(std::fabs(x[0]), std::fabs(x[1]));
            env_ += (peak > env_ ? atk : rel) * (peak - env_);
            const float gain = makeup * (env_ > threshold ? std::pow(env_ / threshold, -0.875f) : 1.0f);

            phase_ += 0.8f / sr_;
            if (phase_ >= 1.0f) phase_ -= 1.0f;
            const float lfo = std::sin(kTwoPi * phase_);

            for (int n = 0; n < 2; ++n)
            {
                Channel& c = ch_[n];
                float s = c.eq2.process(c.eq1.process(x[n] * gain));

                if (dirty) {
                    float out = 0.0f;
                    const float step = (s - c.last) / kOs;
                    for (int k = 1; k <= kOs; ++k) {
                        float u = c.up2.process(c.up1.process(c.last + step * k));
                        out = c.dn2.process(c.dn1.process(clip(u * drive)));
                    }
                    c.last = s;
                    s = out * level;
                } else {
                    s = clip(s * 1.2f) / 1.2f;      // gentle safety rounding
                    c.last = s;
                }
                s = c.lp2.process(c.lp1.process(s));

                // Chorus: short modulated delay, opposite sweep on each side.
                const float ms = 7.0f + (n == 0 ? 2.2f : -2.2f) * lfo;
                c.chorus.write(c.bbdIn.process(s));
                const float wet = c.bbdOut.process(c.chorus.readLinear(ms * 0.001f * sr_));
                s += chorus_ * (0.85f * wet - 0.25f * s);

                // Echo: darkened repeats.
                float tap = c.echo.readLinear(time_);
                tap = c.echoHp.process(c.echoLp.process(tap));
                c.echo.write(s + tap * 0.38f);
                s += tap * echo_ * 0.8f;

                if (n < ctx.numOutputs) ctx.outputs[n][i] = s * vol_;
            }
        }
    }

private:
    void setVoicing(int mode)
    {
        mode_ = mode;
        float hp = 90, f1 = 400, g1 = -4, f2 = 3200, g2 = 5, lp = 9000;            // CLN2: clear
        if (mode == kCln1) { hp = 160; f1 = 850;  g1 = 7; f2 = 2500; g2 = 1; lp = 6000; }
        if (mode == kEdge) { hp = 220; f1 = 900;  g1 = 6; f2 = 2600; g2 = 3; lp = 5200; }
        if (mode == kDist) { hp = 300; f1 = 1000; g1 = 9; f2 = 2800; g2 = 2; lp = 4300; }
        for (Channel& c : ch_) {
            c.hp.setCoeffs(BiquadCoeffs::highpass(sr_, hp));
            c.eq1.setCoeffs(BiquadCoeffs::peak(sr_, f1, 0.8f, g1));
            c.eq2.setCoeffs(BiquadCoeffs::peak(sr_, f2, 0.7f, g2));
            c.lp1.setCoeffs(BiquadCoeffs::lowpass(sr_, lp, 0.54f));
            c.lp2.setCoeffs(BiquadCoeffs::lowpass(sr_, lp, 1.31f));
            const double osr = sr_ * (double)kOs;
            c.up1.setCoeffs(BiquadCoeffs::lowpass(osr, sr_ * 0.42f, 0.54f));
            c.up2.setCoeffs(BiquadCoeffs::lowpass(osr, sr_ * 0.42f, 1.31f));
            c.dn1.setCoeffs(BiquadCoeffs::lowpass(osr, sr_ * 0.42f, 0.54f));
            c.dn2.setCoeffs(BiquadCoeffs::lowpass(osr, sr_ * 0.42f, 1.31f));
            c.bbdIn.setCoeffs(BiquadCoeffs::lowpass(sr_, 6500.0f));
            c.bbdOut.setCoeffs(BiquadCoeffs::lowpass(sr_, 6500.0f));
            c.echoLp.setCoeffs(BiquadCoeffs::lowpass(sr_, 3500.0f));
            c.echoHp.setCoeffs(BiquadCoeffs::highpass(sr_, 180.0f));
        }
    }

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name = "Arena 100";
        info.vendor = "Homebrew";
        info.uniqueId = MPC_FOURCC('H','l','E','i');
        info.version = 1000;
        info.isInstrument = false;
        info.numInputs = 2;
        info.numOutputs = 2;
        info.tailSamples = 44100 * 4;
        return info;
    }

    Channel ch_[2];
    float sr_ = 44100.0f, env_ = 0, phase_ = 0, vol_ = 1, in_ = 1, chorus_ = 0, echo_ = 0, time_ = 1;
    int mode_ = -1;
};

MPC_PLUGIN_ENTRY(Arena100)
