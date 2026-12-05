#include "deft_lerobot/bridge_protocol.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <format>
#include <numbers>
#include <span>
#include <string>
#include <vector>

namespace deft_lerobot
{

// The frames carry numbers in the host's order; both targets (x86-64, ARM64) are little-endian.
static_assert(std::endian::native == std::endian::little);

namespace
{

template <typename T>
void append(std::vector<std::byte> & frame, T value)
{
    const auto bytes = std::bit_cast<std::array<std::byte, sizeof(T)>>(value);
    frame.insert(frame.end(), bytes.begin(), bytes.end());
}

}  // namespace

std::vector<std::byte> encodeState(
    double stamp_s,
    std::span<const double> measured,
    std::span<const double> commanded,
    std::span<const double> effort)
{
    std::vector<std::byte> frame;
    frame.reserve(sizeof(double) * (1 + measured.size() + commanded.size() + effort.size()));
    append(frame, stamp_s);
    for (const auto values : {measured, commanded, effort})
    {
        for (const double value : values)
        {
            append(frame, value);
        }
    }
    return frame;
}

std::vector<std::byte> encodeImageSize(std::uint32_t height, std::uint32_t width)
{
    std::vector<std::byte> frame;
    frame.reserve(2 * sizeof(std::uint32_t));
    append(frame, height);
    append(frame, width);
    return frame;
}

std::expected<std::vector<double>, std::string> decodePositions(
    std::span<const std::byte> frame, std::size_t joints)
{
    if (frame.size() != joints * sizeof(double))
    {
        return std::unexpected(
            std::format(
                "{} bytes of positions, {} expected ({} float64)",
                frame.size(),
                joints * sizeof(double),
                joints));
    }
    std::vector<double> positions(joints);
    std::memcpy(positions.data(), frame.data(), frame.size());
    if (!std::ranges::all_of(positions, [](double value) { return std::isfinite(value); }))
    {
        return std::unexpected("a position is not finite");
    }
    return positions;
}

std::vector<double> jogVelocities(
    std::span<const double> target,
    std::span<const double> measured,
    const std::vector<bool> & continuous,
    double gain,
    double max_velocity_rad_s)
{
    const std::size_t joints = std::min(target.size(), measured.size());
    std::vector<double> velocities(joints);
    for (std::size_t i = 0; i < joints; ++i)
    {
        double error = target[i] - measured[i];
        if (i < continuous.size() && continuous[i])
        {
            error = std::remainder(error, 2.0 * std::numbers::pi);
        }
        velocities[i] = std::clamp(gain * error, -max_velocity_rad_s, max_velocity_rad_s);
    }
    return velocities;
}

std::vector<double> stepReference(
    std::span<const double> target,
    std::span<const double> reference,
    std::span<const double> measured,
    const std::vector<bool> & continuous,
    double max_step_rad,
    double max_lead_rad)
{
    const std::size_t joints = std::min({target.size(), reference.size(), measured.size()});
    std::vector<double> next(joints);
    for (std::size_t i = 0; i < joints; ++i)
    {
        const bool turns = i < continuous.size() && continuous[i];
        const auto apart = [turns](double to, double from) {
            return turns ? std::remainder(to - from, 2.0 * std::numbers::pi) : to - from;
        };
        const double stepped =
            reference[i] + std::clamp(apart(target[i], reference[i]), -max_step_rad, max_step_rad);
        next[i] =
            measured[i] + std::clamp(apart(stepped, measured[i]), -max_lead_rad, max_lead_rad);
    }
    return next;
}

}  // namespace deft_lerobot
