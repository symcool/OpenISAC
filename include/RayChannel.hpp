#ifndef OPENISAC_RAY_CHANNEL_HPP
#define OPENISAC_RAY_CHANNEL_HPP

#include <complex>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ray {
using IQ = std::complex<float>;
constexpr int tile = 4096;

// Little endian wire format shared with scripts/raytrace/bridge.py.
// RX 0 = downlink (also used for reciprocal TDD uplink), RX 1..N = monostatic.
struct Path {
    uint32_t rx;
    float delay_s, doppler_hz, re, im;
};
struct Header {
    uint64_t magic, produced, consumed, period;
    double fs, carrier;
    uint32_t outputs, capacity;
    uint64_t slots;
};
static_assert(sizeof(Path) == 20 && sizeof(Header) == 64);
struct Settings {
    std::string backend = "auto";
    int taps = 32, workers = 0, device = 0;
    int fft_threshold = 192;
    double max_delay_us = 20;
    float gain = 1;
};

struct Weight {
    float re, im, dre, dim;
};

#ifdef OPENISAC_RAY_CUDA
class Gpu {
public:
    virtual ~Gpu() = default;
    virtual IQ* output() = 0;
    virtual void run(const IQ* input, const Weight* weights, const int* lengths, int count, IQ* const* out,
                     float sigma, uint64_t sample) = 0;
};
std::unique_ptr<Gpu> make_gpu(int device, int outputs, int history, int max_count, int threshold);
#endif

/** @brief Snapshot reader. Only the producer writes a slot until its publication.
 * The consumer acknowledges a slot after taking a private copy. */
class Reader {
public:
    Reader(const std::string& session, double fs, double fc, uint32_t outputs);
    ~Reader();
    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;
    /** @brief Update the snapshots bracketing the given absolute input sample. */
    void advance(uint64_t sample);
    std::vector<Path> previous, next;
    uint64_t start = 0, period = 0, late = 0;
    bool has_next = false;

private:
    int _fd = -1;
    uint64_t _sequence = 0;
    uint64_t _slots = 0;
    size_t _capacity = 0;
    bool read(std::vector<Path>& paths);
};

/** @brief Convert absolute-delay rays to a time-varying complex FIR.
 * input must contain history() previous samples and lookahead() future samples.
 * Its first sample is at time sample-history(). */
class Engine {
public:
    Engine(Settings cfg, int outputs, int max_count, double fs, double fc, int offset);
    /** @brief Apply two consecutive path snapshots to a block starting at the given sample. */
    void process(const IQ* input, IQ* const* out, int count, uint64_t sample, const std::vector<Path>& a,
                 const std::vector<Path>& b, uint64_t start, uint64_t period, int first_rx = 0,
                 float sigma = 0);
    /** @brief Number of future input samples needed after the block. */
    int lookahead() const { return _cfg.taps / 2; }
    /** @brief Number of past input samples needed before the block. */
    int history() const { return _length - lookahead(); }
    /** @brief Return true when the active IQ processing backend is CUDA. */
    bool cuda() const;
    /** @brief Pinned destination for max_count blocks, valid until next process call. */
    IQ* output(int index) const;

private:
    Settings _cfg;
    int _outputs, _max_count, _length, _offset, _workers;
    double _fs, _fc;
    std::vector<float> _bank;
    std::vector<Weight> _weights;
    std::vector<int> _lengths;
#ifdef OPENISAC_RAY_CUDA
    std::unique_ptr<Gpu> _gpu;
#endif
};
} // namespace ray
#endif
