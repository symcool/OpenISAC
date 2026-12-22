#ifndef NR_BG2_HPP
#define NR_BG2_HPP

#include <cmath>
#include <cstdint>

/** @brief BG2, Zc=64, rv0, E=1024. Indices include the punctured columns and filler. */
namespace nr_bg2 {
// First ten check layers of BG2, lifting set 0. Known-zero columns 8 and 9
// need no edges. Later parity columns are never transmitted with this RV/E.
struct Edge {
    uint8_t column, shift;
};
struct Row {
    int degree;
    Edge edges[8];
};
struct Graph {
    Row rows[10];
};
inline constexpr Graph kGraph{{{7, {{0, 9}, {1, 53}, {2, 12}, {3, 26}, {6, 61}, {10, 0}, {11, 0}}},
                               {8, {{0, 39}, {3, 38}, {4, 61}, {5, 61}, {6, 34}, {7, 28}, {11, 0}, {12, 0}}},
                               {7, {{0, 17}, {1, 50}, {3, 44}, {4, 52}, {10, 1}, {12, 0}, {13, 0}}},
                               {8, {{1, 8}, {2, 58}, {4, 30}, {5, 40}, {6, 17}, {7, 54}, {10, 0}, {13, 0}}},
                               {4, {{0, 51}, {1, 22}, {11, 7}, {14, 0}}},
                               {6, {{0, 39}, {1, 41}, {5, 2}, {7, 31}, {11, 39}, {15, 0}}},
                               {5, {{0, 27}, {5, 36}, {7, 45}, {11, 30}, {16, 0}}},
                               {6, {{1, 1}, {5, 19}, {7, 12}, {11, 3}, {13, 52}, {17, 0}}},
                               {4, {{0, 14}, {1, 30}, {12, 38}, {18, 0}}},
                               {4, {{1, 11}, {10, 61}, {11, 55}, {19, 0}}}}};

/** @brief Retained-word index of the j-th transmitted bit after QPSK bit interleaving. */
inline constexpr int index(int j) {
    const int selected = (j >> 1) + 512 * (j & 1);
    return selected + (selected < 384 ? 128 : 256);
}

/** @brief Rotate one lifted column to the right by the edge shift. */
inline uint64_t rotate(uint64_t x, int s) {
    return (x >> s) | (x << ((64 - s) & 63));
}

/** @brief Compute the 64 parity checks of a lifted base-graph row. */
inline uint64_t syndrome(const Row& row, const uint64_t* word) {
    uint64_t v = 0;
    for (int i = 0; i < row.degree; ++i)
        v ^= rotate(word[row.edges[i].column], row.edges[i].shift);
    return v;
}

/** @brief Solve the four coupled parity columns, then the six triangular ones. */
inline void encode(const Graph& graph, const uint8_t* input, uint64_t* word) {
    for (int c = 0; c < 8; ++c) {
        uint64_t value = 0;
        for (int b = 0; b < 8; ++b)
            value |= uint64_t(input[8 * c + b]) << (8 * b);
        word[c] = value;
    }
    for (int c = 8; c < 20; ++c)
        word[c] = 0;
    const auto* rows = graph.rows;
    const uint64_t s0 = syndrome(rows[0], word), s1 = syndrome(rows[1], word);
    const uint64_t s2 = syndrome(rows[2], word), s3 = syndrome(rows[3], word);
    word[10] = rotate(s0 ^ s1 ^ s2 ^ s3, 63);
    word[11] = s0 ^ word[10];
    word[12] = s1 ^ word[11];
    word[13] = s3 ^ word[10];
    for (int i = 4; i < 10; ++i)
        word[10 + i] = syndrome(rows[i], word);
}

/** @brief Update one lane in a QC layer. Each row touches a given column at most once. */
inline void update(const Row& row, int lane, float* belief, float* messages, float norm) {
    float extrinsic[8];
    float first = 1.0e20f, second = first;
    int parity = 0;
    for (int e = 0; e < row.degree; ++e) {
        const auto edge = row.edges[e];
        const int bit = 64 * edge.column + ((lane + edge.shift) & 63);
        float v = belief[bit] - messages[64 * e + lane];
        extrinsic[e] = v;
        parity ^= v < 0;
        float a = fabsf(v);
        second = fminf(second, fmaxf(first, a));
        first = fminf(first, a);
    }
    for (int e = 0; e < row.degree; ++e) {
        const auto edge = row.edges[e];
        const int bit = 64 * edge.column + ((lane + edge.shift) & 63);
        float v = extrinsic[e];
        float m = norm * (fabsf(v) == first ? second : first);
        if (parity ^ (v < 0))
            m = -m;
        messages[64 * e + lane] = m;
        belief[bit] = v + m;
    }
}
} // namespace nr_bg2
#endif // NR_BG2_HPP
