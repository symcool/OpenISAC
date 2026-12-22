#include "RayChannel.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace ray;
constexpr double fs = 50e6, fc = 2.4e9, pi = 3.141592653589793;

double nmse(const std::vector<IQ>& got, const std::vector<IQ>& ref) {
    double error = 0, energy = 0;
    for (size_t n = 0; n < ref.size(); n++) {
        error += std::norm(got[n] - ref[n]);
        energy += std::norm(ref[n]);
    }
    return 10 * log10(error / energy + 1e-20);
}
int main(int argc, char** argv) {
    bool gpu = argc > 1 && std::string(argv[1]) == "cuda";
    int N = 115200;
    Settings s;
    s.backend = "cpu";
    s.taps = 48;
    int outputs = 5;
    Engine cpu(s, outputs, N, fs, fc, 0);
    std::vector<IQ> input(cpu.history() + N + cpu.lookahead()), ref(N * outputs), test(ref.size());
    std::vector<IQ*> dest(outputs);
    std::vector<Path> a, b;
    constexpr double fd = -42;
    constexpr double delay = 3.375;
    constexpr int period = 2500000;
    for (int r = 0; r < outputs; r++) {
        IQ g = std::polar(1.f, r * .4f);
        a.push_back({uint32_t(r), float(delay / fs), fd, g.real(), g.imag()});
        g *= std::polar(1.f, float(2 * pi * fd * period / fs));
        b.push_back({uint32_t(r), float(delay / fs - fd * period / fs / fc), fd, g.real(), g.imag()});
        dest[r] = test.data() + r * N;
    }
    std::reverse(b.begin(), b.end());
    double worst = -200;
    for (int f = -45; f <= 45; f += 3) {
        double omega = 2 * pi * f / 100;
        for (int n = -cpu.history(); n < N + cpu.lookahead(); n++)
            input[n + cpu.history()] = std::polar(1., omega * n);
        cpu.process(input.data(), dest.data(), N, 0, a, b, 0, period);
        for (int r = 0; r < outputs; r++)
            for (int n = 0; n < N; n++)
                ref[r * N + n] =
                    std::polar(1., omega * (n - delay + fd * n / fc) + 2 * pi * fd * n / fs + r * .4);
        worst = std::max(worst, nmse(test, ref));
    }
    std::cout << "fractional delay + Doppler + steering worst NMSE " << worst << " dB\n";
    if (!(worst < -35))
        return 1;
    std::mt19937 gen(47);
    std::normal_distribution<float> norm;
    for (auto& z : input)
        z = {norm(gen), norm(gen)};
    for (int paths : {1, 8, 32, 128}) {
        a.clear();
        for (int r = 0; r < outputs; r++)
            for (int i = 0; i < paths; i++)
                a.push_back({uint32_t(r), float((i * 7 + .36) / fs), float(i - 24), norm(gen), norm(gen)});
        cpu.process(input.data(), dest.data(), N, 0, a, a, 0, period);
        ref = test;
        for (int threshold : {10000, 0}) {
            if (!gpu && threshold == 0)
                continue;
            s.backend = gpu ? "cuda" : "cpu";
            s.fft_threshold = threshold;
            Engine engine(s, outputs, N, fs, fc, 0);
            auto process = [&]() { engine.process(input.data(), dest.data(), N, 0, a, a, 0, period); };
            process();
            double err = nmse(test, ref);
            if (!(err < -50))
                throw std::runtime_error("engine mismatch " + std::to_string(err));
            auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < 30; i++)
                process();
            auto ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() /
                30;
            std::cout << s.backend << " " << (threshold ? "direct" : "fft") << " paths=" << paths
                      << " NMSE=" << err << " dB ms=" << ms << std::endl;
        }
    }
    a.clear();
    cpu.process(input.data(), dest.data(), N, 0, a, a, 0, period);
    for (auto z : test)
        if (z != IQ{})
            return 1;
    if (argc > 2 && std::string(argv[2]) == "sweep") {
        std::cout << "rate_msps,outputs,paths,mean_ms,p99_ms,compute_msps\n";
        for (double rate : {10e6, 25e6, 50e6, 100e6})
            for (int rx : {2, 5, 9}) {
                Settings opt;
                opt.backend = gpu ? "cuda" : "cpu";
                opt.taps = 48;
                Engine bench(opt, rx, N, rate, fc, 0);
                input.resize(bench.history() + N + bench.lookahead());
                test.resize(N * rx);
                dest.resize(rx);
                for (int r = 0; r < rx; r++)
                    dest[r] = bench.cuda() ? bench.output(r) : test.data() + r * N;
                for (int paths : {4, 32, 128}) {
                    a.clear();
                    for (int r = 0; r < rx; r++)
                        for (int i = 0; i < paths; i++)
                            a.push_back({uint32_t(r), float((i * .14 + .02) * 1e-6), float(i - 20), norm(gen),
                                         norm(gen)});
                    std::vector<double> times;
                    for (int i = -3; i < 100; i++) {
                        auto now = std::chrono::steady_clock::now();
                        bench.process(input.data(), dest.data(), N, 0, a, a, 0, period, 0, gpu ? 1e-5f : 0.f);
                        if (i >= 0)
                            times.push_back(std::chrono::duration<double, std::milli>(
                                                std::chrono::steady_clock::now() - now)
                                                .count());
                    }
                    std::sort(times.begin(), times.end());
                    double mean = std::accumulate(times.begin(), times.end(), 0.) / times.size();
                    std::cout << rate / 1e6 << "," << rx << "," << paths << "," << mean << "," << times[98]
                              << "," << N / (1000 * mean) << std::endl;
                }
            }
    }
    return 0;
}
