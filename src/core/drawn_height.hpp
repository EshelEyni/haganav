#pragma once

// Drawn heights. The camera sits only 45 to 70 m up in play, so a real 66 m
// tower would come close to it, or poke past it. Buildings up to
// kFullHeightLimit are drawn at their real height. Taller ones are squeezed,
// and no drawn building goes above kMaxDrawnHeight. See drawnHeight() and docs/art-direction.md.
//
// This header is tiny on purpose. The camera needs kMaxDrawnHeight to set its
// closest zoom, but it has nothing to do with map files. So it includes this
// header, not the building shape module.

namespace haganav::core {

inline constexpr float kFullHeightLimit = 12.0F; // meters; at or below this, no change
inline constexpr float kMaxDrawnHeight = 30.0F;  // meters; the cap for every drawn height

// The squeeze bends the extra height above kFullHeightLimit toward the cap.
// With the limit at or above the cap, there would be no room left to bend
// into, and drawnHeight() could go past the cap. The compiler checks this.
static_assert(kFullHeightLimit < kMaxDrawnHeight);

// The height to draw for a building that is really `height` meters tall.
// Up to kFullHeightLimit, it returns `height` unchanged. Above that, the
// extra height is squeezed along a smooth curve that bends toward
// kMaxDrawnHeight. A taller building never gets a lower drawn height, so
// towers still stand above their neighbors. The result is never above
// kMaxDrawnHeight.
//
// drawnHeight(NaN) returns NaN. Every comparison with NaN is false, so NaN
// takes the squeeze path, and NaN in gives NaN out. The map loader rejects
// heights that are not finite, so no real building is NaN.
[[nodiscard]] float drawnHeight(float height);

} // namespace haganav::core
