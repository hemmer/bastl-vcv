#pragma once
#include <rack.hpp>

using namespace rack;

// Declare the Plugin, defined in plugin.cpp
extern Plugin *pluginInstance;
extern Model *modelKompas;
extern Model *modelABC;

// Creates a Butterworth 2*Nth order highpass filter for blocking DC
template <int N, typename T> struct DCBlockerT {

    DCBlockerT() { setFrequency(0.1f); }

    // set frequency (in normalised units, 0 < fc < 1)
    void setFrequency(float fc) {
        fc_ = fc;
        recalculateCoefficients();
    }

    T process(T x) {
        for (int idx = 0; idx < N; idx++) {
            x = blockDCFilter[idx].process(x);
        }
        return x;
    }

  private:
    // https://www.earlevel.com/main/2016/09/29/cascading-filters/
    void recalculateCoefficients() {

        float poleInc = M_PI / order;
        float firstAngle = poleInc / 2;

        for (int idx = 0; idx < N; idx++) {
            float Q = 1.0f / (2.0f * std::cos(firstAngle + idx * poleInc));
            blockDCFilter[idx].setParameters(dsp::TBiquadFilter<T>::HIGHPASS, fc_, Q, 1.0f);
        }
    }

    float fc_;
    static const int order = 2 * N;

    dsp::TBiquadFilter<T> blockDCFilter[N];
};

typedef DCBlockerT<2, float> DCBlocker;
typedef DCBlockerT<2, simd::float_4> DCBlocker4;