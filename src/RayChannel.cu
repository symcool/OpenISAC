#include "RayChannel.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>

#include <cuda_runtime.h>
#include <cufft.h>

namespace ray {
namespace {
void check(cudaError_t status) {
    if (status != cudaSuccess)
        throw std::runtime_error(cudaGetErrorString(status));
}
void fft_check(cufftResult status) {
    if (status != CUFFT_SUCCESS)
        throw std::runtime_error("ray cuFFT failed: " + std::to_string(status));
}
template <class T> struct Buffer {
    T* host = nullptr;
    T* dev = nullptr;
    ~Buffer() {
        cudaFree(dev);
        cudaFreeHost(host);
    }
    void allocate(size_t count, bool pinned = true) {
        check(cudaMalloc(&dev, count * sizeof(T)));
        if (pinned)
            check(cudaMallocHost(&host, count * sizeof(T)));
    }
    void upload(const void* source, size_t count, cudaStream_t stream) {
        memcpy(host, source, count * sizeof(T));
        check(cudaMemcpyAsync(dev, host, count * sizeof(T), cudaMemcpyHostToDevice, stream));
    }
};

__device__ unsigned mix(unsigned x) {
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    return x ^ (x >> 16);
}
__device__ float2 noise(float2 v, float sigma, uint64_t index, int rx) {
    if (sigma > 0) {
        unsigned seed = mix(unsigned(index >> 32) ^ mix(rx + 1));
        unsigned n = unsigned(index);
        float u = ((mix(n ^ seed) >> 9) + 0.5f) * 0x1p-23f;
        float angle = mix(n ^ mix(seed + 17)) * 0x1.921fb6p-30f;
        float r = sigma * sqrtf(-2.f * __logf(u)), s, c;
        __sincosf(angle, &s, &c);
        v.x += r * c;
        v.y += r * s;
    }
    return v;
}
__global__ void direct(const float2* x, const Weight* w, const int* lengths, float2* y, int count, int length,
                       float sigma, uint64_t sample) {
    int n = blockIdx.x * blockDim.x + threadIdx.x;
    if (n >= count)
        return;
    int r = blockIdx.y;
    int row = (n / tile) * gridDim.y + r;
    w += row * length;
    float t = n % tile;
    float2 v = {0, 0};
    for (int j = 0; j < lengths[row]; j++) {
        Weight h = w[j];
        float a = h.re + t * h.dre, b = h.im + t * h.dim;
        float2 z = x[length + n - j];
        v.x += a * z.x - b * z.y;
        v.y += a * z.y + b * z.x;
    }
    y[r * count + n] = noise(v, sigma, sample + n, r);
}

// Each overlap-save tile packs one input and a value/slope FIR per receiver.
constexpr int fft_size = tile * 2;
__global__ void pack(const float2* x, const Weight* w, float2* data, int count, int length, int outputs) {
    int j = threadIdx.x + blockIdx.x * blockDim.x;
    int row = blockIdx.y, group = 2 * outputs + 1, part = row % group;
    int k = row / group;
    float2 v = {0, 0};
    if (part == 0) {
        int idx = k * tile + j;
        if (idx < length + count)
            v = x[idx];
    } else if (j < length) {
        Weight h = w[(k * outputs + (part - 1) / 2) * length + j];
        v = part % 2 ? make_float2(h.re, h.im) : make_float2(h.dre, h.dim);
    }
    data[row * fft_size + j] = v;
}
__global__ void product(float2* data, int group) {
    int j = threadIdx.x + blockIdx.x * blockDim.x;
    int row = blockIdx.y;
    if (row % group == 0)
        return;
    float2 x = data[(row - row % group) * fft_size + j], h = data[row * fft_size + j];
    data[row * fft_size + j] =
        make_float2((x.x * h.x - x.y * h.y) / fft_size, (x.x * h.y + x.y * h.x) / fft_size);
}
__global__ void unpack(const float2* data, float2* out, int count, int length, float sigma, uint64_t sample) {
    int n = threadIdx.x + blockIdx.x * blockDim.x;
    if (n >= count)
        return;
    int r = blockIdx.y;
    int idx = ((n / tile) * (2 * gridDim.y + 1) + 1 + 2 * r) * fft_size + length + n % tile;
    float2 a = data[idx], b = data[idx + fft_size];
    out[r * count + n] =
        noise(make_float2(a.x + b.x * (n % tile), a.y + b.y * (n % tile)), sigma, sample + n, r);
}
class Device final : public Gpu {
    Buffer<float2> _x, _y, _fft;
    Buffer<Weight> _w;
    Buffer<int> _sizes;
    cudaStream_t _stream = nullptr;
    cufftHandle _plan = 0;
    int _length = 0, _outputs = 0, _batch = 0, _threshold = 0;

public:
    ~Device() override {
        if (_plan)
            cufftDestroy(_plan);
        if (_stream)
            cudaStreamDestroy(_stream);
    }
    void init(int outputs, int length, int max_count, int threshold) {
        _length = length;
        _outputs = outputs;
        _threshold = threshold;
        check(cudaStreamCreateWithFlags(&_stream, cudaStreamNonBlocking));
        int tiles = (max_count + tile - 1) / tile;
        _x.allocate(max_count + length);
        _y.allocate(max_count * outputs);
        _sizes.allocate(tiles * outputs);
        _w.allocate(tiles * outputs * length);
        _batch = tiles * (2 * outputs + 1);
        if (length <= tile && threshold < length && _batch <= 1024) {
            _fft.allocate(size_t(_batch) * fft_size, false);
            fft_check(cufftPlan1d(&_plan, fft_size, CUFFT_C2C, _batch));
            fft_check(cufftSetStream(_plan, _stream));
        }
    }
    IQ* output() override { return reinterpret_cast<IQ*>(_y.host); }
    void run(const IQ* input, const Weight* weights, const int* lengths, int count, IQ* const* out,
             float sigma, uint64_t sample) override {
        int rows = ((count + tile - 1) / tile) * _outputs;
        const int active = *std::max_element(lengths, lengths + rows);
        dim3 grid((count + 255) / 256, _outputs);
        if (_plan && active >= _threshold) {
            _x.upload(input, count + _length, _stream);
            _w.upload(weights, rows * _length, _stream);
            dim3 full(fft_size / 256, _batch);
            // The final call may have fewer valid rows than the fixed batch.
            if (rows < _batch / (2 * _outputs + 1) * _outputs)
                check(cudaMemsetAsync(
                    _w.dev + rows * _length, 0,
                    (_batch / (2 * _outputs + 1) * _outputs - rows) * _length * sizeof(Weight), _stream));
            pack<<<full, 256, 0, _stream>>>(_x.dev, _w.dev, _fft.dev, count, _length, _outputs);
            fft_check(cufftExecC2C(_plan, _fft.dev, _fft.dev, CUFFT_FORWARD));
            product<<<full, 256, 0, _stream>>>(_fft.dev, 2 * _outputs + 1);
            fft_check(cufftExecC2C(_plan, _fft.dev, _fft.dev, CUFFT_INVERSE));
            unpack<<<grid, 256, 0, _stream>>>(_fft.dev, _y.dev, count, _length, sigma, sample);
        } else {
            // The direct kernel only needs the active tail of the input history.
            // Pack the corresponding FIR prefixes in the existing pinned buffer.
            _x.upload(input + (_length - active), count + active, _stream);
            if (active > 0) {
                for (int r = 0; r < rows; ++r)
                    memcpy(_w.host + r * active, weights + r * _length, active * sizeof(Weight));
                check(cudaMemcpyAsync(_w.dev, _w.host, rows * active * sizeof(Weight), cudaMemcpyHostToDevice,
                                      _stream));
            }
            _sizes.upload(lengths, rows, _stream);
            direct<<<grid, 256, 0, _stream>>>(_x.dev, _w.dev, _sizes.dev, _y.dev, count, active, sigma,
                                              sample);
        }
        check(cudaGetLastError());
        check(cudaMemcpyAsync(_y.host, _y.dev, count * _outputs * sizeof(float2), cudaMemcpyDeviceToHost,
                              _stream));
        check(cudaStreamSynchronize(_stream));
        for (int r = 0; r < _outputs; r++)
            if (out[r] != output() + count * r)
                memcpy(static_cast<void*>(out[r]), _y.host + count * r, count * sizeof(IQ));
    }
};
} // namespace
std::unique_ptr<Gpu> make_gpu(int device, int outputs, int length, int max_count, int threshold) {
    int n = 0;
    if (cudaGetDeviceCount(&n) != cudaSuccess || !n)
        return {};
    check(cudaSetDevice(device));
    auto result = std::make_unique<Device>();
    result->init(outputs, length, max_count, threshold);
    return result;
}
} // namespace ray
