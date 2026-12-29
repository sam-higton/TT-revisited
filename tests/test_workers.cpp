// Synthetic checks only. Run this test even when no disc is available.
// The race skins its riders on Workers' threads, so the blend has to give
// the same bits there as on the drawing thread.
#include "game/workers.h"

#include "gt4r/formats/model/mdls_skin.h"
#include "render/math3d.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using tt::game::Workers;
namespace mdls = gt4r::mdls;

void check(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}

void every_index_once() {
    for (unsigned threads : {1u, 2u, 3u, 8u}) {
        Workers workers(threads);
        check(workers.threads() >= 1 && workers.threads() <= threads, "thread count");
        for (size_t n : {size_t(0), size_t(1), size_t(2), size_t(13), size_t(1000)}) {
            std::vector<std::atomic<int>> calls(n);
            // Repeat on the same pool: a race screen runs it every picture.
            const int rounds = n > 100 ? 20 : 2000;
            for (int round = 0; round < rounds; ++round)
                workers.run(n, [&](size_t k) { calls.at(k).fetch_add(1, std::memory_order_relaxed); });
            for (size_t k = 0; k < n; ++k)
                check(calls[k] == rounds, "index " + std::to_string(k) + " of " + std::to_string(n) + " with " +
                                              std::to_string(threads) + " threads");
        }
    }
}

void errors() {
    Workers workers(4);
    std::array<std::atomic<int>, 13> calls{};
    for (int round = 0; round < 200; ++round) {
        bool thrown = false;
        try {
            workers.run(calls.size(), [&](size_t k) {
                ++calls[k];
                if (k == 5 || k == 9) throw std::runtime_error("refused");
            });
        } catch (const std::runtime_error& e) {
            thrown = std::string(e.what()) == "refused";
        }
        check(thrown, "an exception reaches the caller");
        // The other indices still ran, and the pool takes the next job.
        workers.run(calls.size(), [&](size_t k) { ++calls[k]; });
    }
    for (const auto& n : calls) check(n == 400, "every index ran despite the exception");
}

// A small generator, so every platform skins the same figures.
struct Lcg {
    gt3r::u32 state;
    gt3r::u32 next() { return state = state * 1664525u + 1013904223u; }
    float unit() { return float(next() >> 8) / float(1 << 24); } // [0, 1)
    float around(float size) { return (unit() * 2 - 1) * size; }
};

struct Figure {
    mdls::Palette palette;
    std::vector<mdls::SkinVertex> skin;
    std::vector<std::array<gt3r::u32, 6>> out;
    void blend() {
        for (size_t i = 0; i < skin.size(); ++i) {
            float pos[3], normal[3];
            mdls::blend(skin[i], palette, pos, normal);
            std::memcpy(out[i].data(), pos, 12);
            std::memcpy(out[i].data() + 3, normal, 12);
        }
    }
};

Figure figure(gt3r::u32 seed) {
    Lcg random{seed};
    Figure f;
    for (int bone = 0; bone < 24; ++bone)
        f.palette.push_back(gt3r::render::translate({random.around(2), random.around(2), random.around(2)}) *
                            gt3r::render::rotate_y(random.around(3)) * gt3r::render::rotate_x(random.around(3)));
    for (int i = 0; i < 600; ++i) {
        auto& v = f.skin.emplace_back();
        // Both layouts the riders use: packed integers and plain floats.
        v.packed = i % 2 == 0;
        int left = 127;
        for (size_t k = 0; k < 4; ++k) {
            // One slot in eight names a bone past the palette: the identity.
            v.bones[k] = gt3r::u8(random.next() % (i % 8 == 7 ? 32 : 24));
            const int w = k == 3 ? left : int(random.next() % gt3r::u32(left + 1));
            left -= w;
            v.iweight[k] = w;
            v.weights[k] = float(w) / 127;
        }
        for (int j = 0; j < 3; ++j) {
            v.ipos[j] = int(random.next() % 4001) - 2000;
            v.inormal[j] = int(random.next() % 255) - 127;
            v.pos[j] = random.around(1);
            v.normal[j] = random.around(1);
        }
        v.scale = 1.0f / 1024;
    }
    f.out.resize(f.skin.size());
    return f;
}

void same_bits_on_any_thread() {
    std::vector<Figure> alone, shared;
    for (gt3r::u32 rider = 0; rider < 13; ++rider) alone.push_back(figure(20050126u + rider));
    shared = alone;
    for (auto& f : alone) f.blend();
    size_t moved = 0;
    for (const auto& f : alone)
        for (size_t i = 0; i < f.out.size(); ++i) {
            gt3r::u32 before[3];
            std::memcpy(before, f.skin[i].pos, 12);
            moved += !std::equal(before, before + 3, f.out[i].begin());
        }
    check(moved > 13 * 500, "the palette moves the vertices");
    Workers workers(8);
    for (int round = 0; round < 50; ++round) {
        for (auto& f : shared)
            for (auto& v : f.out) v.fill(0);
        workers.run(shared.size(), [&](size_t k) { shared[k].blend(); });
        for (size_t k = 0; k < shared.size(); ++k)
            check(shared[k].out == alone[k].out, "figure " + std::to_string(k) + " skinned on a helper thread");
    }
}
} // namespace

int main() {
    try {
        every_index_once();
        errors();
        same_bits_on_any_thread();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    std::cout << "workers: ok\n";
    return 0;
}
