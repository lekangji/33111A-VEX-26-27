#pragma once

#include <array>
#include <cstdint>
#include <tuple>

namespace field {

// Inches from field center. From the audience, +X is right and +Y is up.
// LemLib headings are degrees clockwise from +Y.
// Override portable field, inside-wall dimensions. Origin is field center.
// https://manuals.vex.com/v5/override/v2.1/appendix-a/
constexpr float FIELD_HALF_IN = 70.2F;

// Official Override Appendix A goal centers, measured from field center.
// Entries are tag ID, X, and Y. IDs 1-4 each identify two opposite goals.
constexpr std::array<std::tuple<std::uint8_t, float, float>, 9> TAG_ANCHORS{{
    {0, 0.0F, 0.0F},
    {1, -47.09F, 23.55F},
    {1, 47.10F, -23.54F},
    {2, -47.09F, -23.54F},
    {2, 47.10F, 23.55F},
    {3, -23.54F, -47.09F},
    {3, 23.55F, 47.10F},
    {4, 23.55F, -47.09F},
    {4, -23.54F, 47.10F},
}};

}  // namespace field
