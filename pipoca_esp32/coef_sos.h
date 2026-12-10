// Gerado com scipy.signal.butter(4, 0.375, 'high', output='sos')  (fs = 16 kHz, fc = 3 kHz)
// Equivale ao [b,a] = butter(4, 0.375, 'high') do MATLAB. Cada linha: {b0, b1, b2, a1, a2} (a0 = 1).

#pragma once
namespace pds {
constexpr int kNumSections = 2;
constexpr float kSos[kNumSections][5] = {
    {1.905044108323e-01f, -3.810088216645e-01f, 1.905044108323e-01f, -4.129187044810e-01f, 7.900857355927e-02f},
    {1.000000000000e+00f, -2.000000000000e+00f, 1.000000000000e+00f, -5.654500738938e-01f, 4.775922500725e-01f}
};
}
