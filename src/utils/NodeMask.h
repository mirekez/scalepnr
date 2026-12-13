#pragma once
#include <array>
#include <cstdint>
#include <format>
#include <string>

template<int Bits>
struct FixedNodeMask
{
    static_assert(Bits >= 256 && Bits % 128 == 0);
    static constexpr int words_count = Bits / 128;
    static constexpr int bit_count = words_count * 128;
    std::array<__uint128_t, words_count> words{};

    // Place optional initial bits in the first two words.
    // Called by mask expressions and search state initialization.
    FixedNodeMask(__uint128_t hi = 0, __uint128_t lo = 0)
    {
        words[0] = lo;
        words[1] = hi;
    }

    // Return the bits shared by the two masks.
    // Called by occupancy and connectivity filters.
    // Each word holds a separate portion of the bit range.
    FixedNodeMask operator&(const FixedNodeMask& v) const
    {
        FixedNodeMask out;
        for (int i = 0; i < words_count; ++i) {
            out.words[i] = words[i] & v.words[i];
        }
        return out;
    }

    // Return the union of two node masks.
    // Called by the loader, routing and diagnostics.
    // Each word holds a separate portion of the bit range.
    FixedNodeMask operator|(const FixedNodeMask& v) const
    {
        FixedNodeMask out;
        for (int i = 0; i < words_count; ++i) {
            out.words[i] = words[i] | v.words[i];
        }
        return out;
    }

    // Invert every bit within this mask's capacity.
    // Called by occupancy and path filters.
    // Each word holds a separate portion of the bit range.
    FixedNodeMask operator~() const
    {
        FixedNodeMask out;
        for (int i = 0; i < words_count; ++i) {
            out.words[i] = ~words[i];
        }
        return out;
    }

    // Keep only the bits common to both masks.
    // Called by routing and mask construction.
    // Each word holds a separate portion of the bit range.
    FixedNodeMask& operator&=(const FixedNodeMask& v)
    {
        for (int i = 0; i < words_count; ++i) {
            words[i] &= v.words[i];
        }
        return *this;
    }

    // Add the bits from another mask.
    // Called by routing and mask construction.
    // Each word holds a separate portion of the bit range.
    FixedNodeMask& operator|=(const FixedNodeMask& v)
    {
        for (int i = 0; i < words_count; ++i) {
            words[i] |= v.words[i];
        }
        return *this;
    }

    // Shift bits toward higher node IDs.
    // Called by routing and fixtures that construct a mask from a node index.
    // A shift can move bits between adjacent words.
    FixedNodeMask operator<<(int s) const
    {
        if (s <= 0) {
            return *this;
        }
        if (s >= bit_count) {
            return {};
        }
        FixedNodeMask out;
        int word_shift = s / 128;
        int bit_shift = s % 128;
        for (int i = words_count - 1; i >= word_shift; --i) {
            out.words[i] |= words[i - word_shift] << bit_shift;
            if (bit_shift != 0 && i - word_shift - 1 >= 0) {
                out.words[i] |= words[i - word_shift - 1] >> (128 - bit_shift);
            }
        }
        return out;
    }

    // Shift bits toward lower node IDs.
    // Called by numeric mask operations.
    // A shift can move bits between adjacent words.
    FixedNodeMask operator>>(int s) const
    {
        if (s <= 0) {
            return *this;
        }
        if (s >= bit_count) {
            return {};
        }
        FixedNodeMask out;
        int word_shift = s / 128;
        int bit_shift = s % 128;
        for (int i = 0; i + word_shift < words_count; ++i) {
            out.words[i] |= words[i + word_shift] >> bit_shift;
            if (bit_shift != 0 && i + word_shift + 1 < words_count) {
                out.words[i] |= words[i + word_shift + 1] << (128 - bit_shift);
            }
        }
        return out;
    }

    // Compare both masks over their full bit range.
    // Called by topology deduplication, availability checks and regressions.
    bool operator==(const FixedNodeMask& v) const
    {
        return words == v.words;
    }

    // Check whether the two masks differ.
    // Called by topology, routing and diagnostic checks.
    bool operator!=(const FixedNodeMask& v) const
    {
        return !(*this == v);
    }

    static int ctz128(__uint128_t x)
    {
        if (x == 0) {
            return 128;
        }
        uint64_t lo = static_cast<uint64_t>(x);
        if (lo != 0) {
            return __builtin_ctzll(lo);
        }
        uint64_t hi = static_cast<uint64_t>(x >> 64);
        return 64 + __builtin_ctzll(hi);
    }

    int firstSetBit() const
    {
        for (int i = 0; i < words_count; ++i) {
            if (words[i] != 0) {
                return i * 128 + ctz128(words[i]);
            }
        }
        return -1;
    }

    int nextSetBit(int from) const
    {
        if (from < 0)
            from = 0;
        if (from >= bit_count)
            return -1;
        int word = from / 128;
        __uint128_t remaining = words[word] & (~__uint128_t{0} << (from % 128));
        while (true) {
            if (remaining)
                return word * 128 + ctz128(remaining);
            if (++word == words_count)
                return -1;
            remaining = words[word];
        }
    }

    bool testBit(int bit) const
    {
        return bit >= 0 && bit < bit_count
            && (words[bit / 128] & (static_cast<__uint128_t>(1) << (bit % 128))) != 0;
    }

    void setBit(int bit)
    {
        if (bit >= 0 && bit < bit_count) {
            words[bit / 128] |= static_cast<__uint128_t>(1) << (bit % 128);
        }
    }

    void clearBit(int bit)
    {
        if (bit >= 0 && bit < bit_count) {
            words[bit / 128] &= ~(static_cast<__uint128_t>(1) << (bit % 128));
        }
    }

    // Enumerate a word in numeric order using native-width bit operations.
    // Called by for_each_set_bit() for every populated word.
    // Each set bit represents a separate callback that can end the traversal.
    template <typename F>
    bool for_each_set_bit128(__uint128_t part, int offset, F&& f) const
    {
        const auto visit_half = [&](uint64_t bits, int base)
        {
            for (; bits; bits &= bits - 1)
                if (f(base + __builtin_ctzll(bits)))
                    return true;
            return false;
        };
        return visit_half(static_cast<uint64_t>(part), offset) ||
               visit_half(static_cast<uint64_t>(part >> 64), offset + 64);
    }

    template <typename F>
    bool for_each_set_bit(F&& f) const
    {
        for (int i = 0; i < words_count; ++i) {
            if (for_each_set_bit128(words[i], i * 128, f)) {
                return true;
            }
        }
        return false;
    }

    std::string str() const
    {
        std::string out;
        out.reserve(256);
        for (int i = words_count - 1; i >= 0; --i) {
            out += std::format("{:016x}{:016x}",
                static_cast<uint64_t>(words[i] >> 64),
                static_cast<uint64_t>(words[i]));
        }
        return out;
    }
};

using NodeMask256 = FixedNodeMask<256>;
using NodeMask1024 = FixedNodeMask<1024>;
// Sparse numeric IDs in database loading, saved routes and existing lookups.
using NodeMask = FixedNodeMask<4096>;

static_assert(sizeof(NodeMask256) == 32);
static_assert(sizeof(NodeMask1024) == 128);
