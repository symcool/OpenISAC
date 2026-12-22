#include "RayChannel.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <system_error>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <unistd.h>
#include <omp.h>

namespace ray {
namespace {
constexpr int phases = 2048;
constexpr double pi = 3.141592653589793;
void fetch(int fd, void* dest, size_t size, off_t offset) {
    if (::pread(fd, dest, size, offset) != static_cast<ssize_t>(size))
        throw std::runtime_error("short ray snapshot read");
}
struct Lock {
    int fd;
    explicit Lock(int f, bool wait) : fd(f) {
        if (!flock(fd, wait ? LOCK_EX : LOCK_EX | LOCK_NB))
            return;
        if (!wait && errno == EWOULDBLOCK) {
            fd = -1;
            return;
        }
        throw std::system_error(errno, std::generic_category());
    }
    ~Lock() {
        if (fd >= 0)
            flock(fd, LOCK_UN);
    }
};
bool finite(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
}
} // namespace
Reader::Reader(const std::string& session, double fs, double fc, uint32_t outputs) {
    _fd = shm_open(("/" + session + ".rays").c_str(), O_RDWR, 0);
    if (_fd < 0)
        throw std::runtime_error("missing ray producer, start scripts/raytrace/run.py first");
    try {
        Header h{};
        fetch(_fd, &h, sizeof(h), 0);
        if (h.magic != 0x314e4f495341494full || h.fs != fs || h.carrier != fc || h.outputs != outputs ||
            !h.capacity || h.capacity > 1048576 || !h.period || h.consumed != 0 || h.slots < 2 ||
            h.slots > 32)
            throw std::runtime_error("incompatible ray session");
        _capacity = h.capacity;
        _slots = h.slots;
        period = h.period;
        previous.reserve(_capacity);
        next.reserve(_capacity);
        if (!read(previous) || !read(next))
            throw std::runtime_error("ray producer has not warmed up");
        has_next = true;
    } catch (...) {
        close(_fd);
        throw;
    }
}
Reader::~Reader() {
    close(_fd);
}
bool Reader::read(std::vector<Path>& paths) {
    Lock guard(_fd, _sequence < 2);
    if (guard.fd < 0)
        return false;
    Header h{};
    fetch(_fd, &h, sizeof(h), 0);
    if (h.produced <= _sequence)
        return false;
    const off_t pos = sizeof(h) + (_sequence % _slots) * (8 + _capacity * sizeof(Path));
    uint64_t count;
    fetch(_fd, &count, 8, pos);
    if (count > _capacity)
        throw std::runtime_error("invalid ray count");
    paths.resize(count);
    fetch(_fd, paths.data(), count * sizeof(Path), pos + 8);
    for (const auto& p : paths) {
        if (p.rx >= h.outputs || !finite(p.delay_s) || p.delay_s < 0 || !finite(p.doppler_hz) ||
            !finite(p.re) || !finite(p.im))
            throw std::runtime_error("invalid ray");
    }
    ++_sequence;
    if (pwrite(_fd, &_sequence, 8, offsetof(Header, consumed)) != 8)
        throw std::runtime_error("cannot acknowledge ray snapshot");
    return true;
}
void Reader::advance(uint64_t sample) {
    for (;;) {
        if (!has_next) {
            has_next = read(next);
            if (!has_next) {
                if (sample - start >= 2 * period)
                    ++late;
                break;
            }
        }
        if (sample - start < period)
            break;
        previous.swap(next);
        next.clear();
        has_next = false;
        start += period;
    }
}
Engine::Engine(Settings cfg, int outputs, int max_count, double fs, double fc, int offset)
    : _cfg(cfg), _outputs(outputs), _max_count(max_count), _offset(offset), _fs(fs), _fc(fc) {
    if (outputs < 1 || max_count < 1 || !(fs > 0 && fc > 0) || cfg.taps < 4 || cfg.taps > 128 ||
        cfg.taps % 2 || !(cfg.max_delay_us > 0 && cfg.max_delay_us * fs * 1e-6 <= 65536) || offset < 0 ||
        offset > 65536 || cfg.workers < 0 || cfg.workers > 256 || !finite(cfg.gain) ||
        !finite(float(cfg.max_delay_us)) ||
        (cfg.backend != "cpu" && cfg.backend != "cuda" && cfg.backend != "auto"))
        throw std::runtime_error("invalid ray engine settings");
    _workers = cfg.workers ? cfg.workers : std::min(outputs, omp_get_max_threads());
    _length = static_cast<int>(ceil(cfg.max_delay_us * fs * 1e-6)) + cfg.taps + offset + 1;
    const size_t rows = static_cast<size_t>(outputs) * ((max_count + tile - 1) / tile);
    if (rows * _length > 32000000)
        throw std::runtime_error("ray filter workspace too large");
    _weights.resize(rows * _length);
    _lengths.resize(rows);
    _bank.resize((phases + 1) * cfg.taps);
    for (int p = 0; p <= phases; p++) {
        double sum = 0;
        auto* row = _bank.data() + p * cfg.taps;
        for (int j = 0; j < cfg.taps; j++) {
            const double x = j - (cfg.taps / 2 - 1) - double(p) / phases;
            const double z = 2 * pi * x / cfg.taps;
            row[j] = (x == 0 ? 1 : sin(pi * x) / (pi * x)) * (0.42 + 0.5 * cos(z) + 0.08 * cos(2 * z));
            sum += row[j];
        }
        for (int j = 0; j < cfg.taps; j++)
            row[j] /= sum;
    }
#ifdef OPENISAC_RAY_CUDA
    if (cfg.backend != "cpu")
        _gpu = make_gpu(cfg.device, outputs, _length, max_count, cfg.fft_threshold);
#endif
    if (cfg.backend == "cuda" && !cuda())
        throw std::runtime_error("CUDA ray engine unavailable");
}
bool Engine::cuda() const {
#ifdef OPENISAC_RAY_CUDA
    return bool(_gpu);
#else
    return false;
#endif
}

IQ* Engine::output(int index) const {
#ifdef OPENISAC_RAY_CUDA
    if (_gpu && index >= 0 && index < _outputs)
        return _gpu->output() + index * _max_count;
#else
    (void)index;
#endif
    return nullptr;
}
void Engine::process(const IQ* input, IQ* const* out, int count, uint64_t sample, const std::vector<Path>& a,
                     const std::vector<Path>& b, uint64_t start, uint64_t period, int first_rx, float sigma) {
    if (count <= 0 || count > _max_count || !period || sample < start)
        throw std::runtime_error("invalid ray time");
    const int tiles = (count + tile - 1) / tile;
    const int rows = tiles * _outputs;
    // Sum paths onto a pair of FIRs per tile. Propagate both snapshots to
    // the SAME instant before blending. This also fades births/deaths and
    // is invariant to the path permutation returned by the ray solver.
    for (int k = 0; k < tiles; k++) {
        const int size = std::min(tile, count - k * tile);
        auto* lengths = _lengths.data() + k * _outputs;
        auto* weights = _weights.data() + k * _outputs * _length;
        for (int r = 0; r < _outputs; r++) {
            std::fill_n(weights + r * _length, lengths[r], Weight{});
            lengths[r] = 0;
        }
        for (int end = 0; end <= 1; end++) {
            const double t = double(sample - start) + k * tile + end * size;
            const double mix = period == UINT64_MAX ? 0 : std::min(1., t / period);
            auto project = [&](const std::vector<Path>& paths, double dt, float scale) {
                if (scale == 0)
                    return;
                for (const auto& p : paths) {
                    const int r = static_cast<int>(p.rx) - first_rx;
                    if (r < 0 || r >= _outputs)
                        continue;
                    const double cycles = p.doppler_hz * dt;
                    const double delay = std::max(0., (p.delay_s - cycles / _fc) * _fs) + _offset;
                    if (delay >= _length - _cfg.taps)
                        throw std::runtime_error("ray exceeds max_delay_us");
                    const int base = int(delay) + 1;
                    lengths[r] = std::max(lengths[r], base + _cfg.taps);
                    const float* fir = _bank.data() + int((delay - int(delay)) * phases + .5) * _cfg.taps;
                    const float c = cos(2 * pi * cycles) * scale * _cfg.gain;
                    const float s = sin(2 * pi * cycles) * scale * _cfg.gain;
                    const float re = c * p.re - s * p.im, im = c * p.im + s * p.re;
                    auto* row = weights + r * _length + base;
                    for (int j = 0; j < _cfg.taps; j++) {
                        if (end) {
                            row[j].dre += re * fir[j];
                            row[j].dim += im * fir[j];
                        } else {
                            row[j].re += re * fir[j];
                            row[j].im += im * fir[j];
                        }
                    }
                }
            };
            project(a, t / _fs, 1 - mix);
            project(b, (t - period) / _fs, mix);
        }
        for (int r = 0; r < _outputs; r++) {
            auto* row = weights + r * _length;
            for (int j = 0; j < lengths[r]; j++) {
                row[j].dre = (row[j].dre - row[j].re) / size;
                row[j].dim = (row[j].dim - row[j].im) / size;
            }
        }
    }
#ifdef OPENISAC_RAY_CUDA
    if (_gpu) {
        _gpu->run(input, _weights.data(), _lengths.data(), count, out, sigma, sample);
        return;
    }
#else
    (void)sigma;
#endif
#pragma omp parallel for schedule(static) num_threads(_workers) if (_workers > 1)
    for (int row = 0; row < rows; row++) {
        const int off = (row / _outputs) * tile;
        const int size = std::min(tile, count - off);
        float* dst = reinterpret_cast<float*>(out[row % _outputs] + off);
        std::fill_n(dst, 2 * size, 0.f);
        for (int j = 0; j < _lengths[row]; j++) {
            const Weight w = _weights[row * _length + j];
            if (w.re == 0 && w.im == 0 && w.dre == 0 && w.dim == 0)
                continue;
            const float* src = reinterpret_cast<const float*>(input + _length + off - j);
#pragma omp simd
            for (int n = 0; n < size; n++) {
                const float re = w.re + n * w.dre, im = w.im + n * w.dim;
                dst[2 * n] += re * src[2 * n] - im * src[2 * n + 1];
                dst[2 * n + 1] += re * src[2 * n + 1] + im * src[2 * n];
            }
        }
    }
}
} // namespace ray
