// The SG_RESULT recording of a homing (or a measurement): every value the stall detection read, with
// its time, in a fixed buffer. When the buffer is full, neighbouring points are merged (the lower
// SG_RESULT with its time stays: a stall is a minimum) and from then on each point covers twice as
// many reads - a homing of any length fits, at a coarser grain.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fcu::steppers {

template <std::size_t N>
class SgRecord {
    static_assert(N >= 2 && N % 2 == 0);

public:
    void reset() noexcept {
        count_ = 0;
        stride_ = 1;
        pending_ = 0;
    }
    /// One read: `t_ms` since the stall detection began (saturates at 65535), `sg` SG_RESULT.
    void add(std::uint32_t t_ms, std::uint16_t sg) noexcept {
        const auto t = static_cast<std::uint16_t>(std::min<std::uint32_t>(t_ms, 0xFFFF));
        if (pending_ == 0 || sg < pending_sg_) {
            pending_sg_ = sg;
            pending_t_ = t;
        }
        if (++pending_ >= stride_) flush();
    }
    /// The reads not yet merged into a point become one (at the end of the homing).
    void finish() noexcept {
        if (pending_ != 0) flush();
    }
    [[nodiscard]] std::size_t size() const noexcept { return count_; }
    /// Reads per point now.
    [[nodiscard]] std::uint32_t stride() const noexcept { return stride_; }
    [[nodiscard]] std::span<const std::uint16_t> t_ms() const noexcept { return std::span(t_).first(count_); }
    [[nodiscard]] std::span<const std::uint16_t> sg() const noexcept { return std::span(sg_).first(count_); }

private:
    void flush() noexcept {
        if (count_ == N) {
            for (std::size_t i = 0; i < N / 2; ++i) {
                const std::size_t k = sg_[2 * i + 1] < sg_[2 * i] ? 2 * i + 1 : 2 * i;
                t_[i] = t_[k];
                sg_[i] = sg_[k];
            }
            count_ = N / 2;
            stride_ *= 2;
        }
        t_[count_] = pending_t_;
        sg_[count_] = pending_sg_;
        ++count_;
        pending_ = 0;
    }

    std::array<std::uint16_t, N> t_{}, sg_{};
    std::size_t count_ = 0;
    std::uint32_t stride_ = 1;
    std::uint32_t pending_ = 0;  ///< reads in the point being built
    std::uint16_t pending_t_ = 0, pending_sg_ = 0;
};

}  // namespace fcu::steppers
