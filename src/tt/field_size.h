#pragma once

#include <array>
#include <cstddef>

namespace tt {
// The disc seats four entries in an event, and the original race tables
// have six columns. Revisited's race events start a wider grid: the
// player and twelve opponents drawn from the motorcycles the event admits.
// License tests, Challenges, split battle and online keep their own sizes.
constexpr int kEventOpponents = 12;
constexpr int kFieldSeats = kEventOpponents + 1;
constexpr int kDiscSeats = 4;

template<class T, std::size_t N> constexpr std::array<T, N> filled(T value) {
    std::array<T, N> out{};
    for (auto& x : out) x = value;
    return out;
}

// Temporary race numbers by entry. -1 keeps the motorcycle's own plate.
using Plates = std::array<int, kFieldSeats>;
constexpr Plates no_plates() { return filled<int, kFieldSeats>(-1); }
} // namespace tt
