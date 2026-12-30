#include "core/art/phone_mesh.hpp"

#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/player.hpp" // lerpFacing

#include <algorithm>
#include <cmath>
#include <numbers>

namespace haganav::core {

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

constexpr float kPhoneThickness = 0.06F; // meters
constexpr float kScreenLift = 0.02F;     // how far the screen stands out of the body
constexpr float kSideFrame = 0.06F;      // the dark frame to the left and right of the screen
constexpr float kEndFrame = 0.11F;       // and at the top and the bottom

// Free air between the head and the phone.
constexpr float kPhoneGap = 0.1F; // meters

// From the feet to the middle of the head of a drawn person. The head is the
// top 23 cm of the person mesh.
constexpr float kHeadMiddle = (kPersonHeight - 0.115F) * kPedestrianFigureScale; // meters

// How far the front of the head and the body stick up when a person lies flat.
constexpr float kLyingDepth = 0.35F * kPedestrianFigureScale; // meters

// Over a person on the ground, the phone stays this high. That is above every
// car, also one with a light bar. So the car that hit the person does not hide it.
constexpr float kLowestPhone = 1.7F; // meters

} // namespace

PhonePlace phonePlace(const Caller& caller, const CollisionMap* solids, float alpha) {
    // The same steps as for the drawn figure in pedestriansInView(), so the
    // phone stays over the head.
    PedestrianPose pose;
    pose.position = lerp(caller.previousPosition, caller.position, alpha);
    pose.facing = lerpFacing(caller.previousFacing, caller.facing, alpha);
    pose.down = caller.down;
    if (solids != nullptr) {
        pose = keepFallClear(pose, *solids);
    }
    // 0 for a person who stands, and a quarter turn for one who lies flat.
    const float tip = pose.down * kPi / 2.0F;
    // A person falls backward, so the head goes away from `facing`.
    const float back = kHeadMiddle * std::sin(tip);
    const float top =
        (kPersonHeight * kPedestrianFigureScale * std::cos(tip)) + (kLyingDepth * std::sin(tip));
    return {.head = {pose.position.x - (back * std::cos(pose.facing)),
                     pose.position.y - (back * std::sin(pose.facing))},
            .bottom = std::max(top + kPhoneGap, kLowestPhone)};
}

std::vector<PhonePlace> phonePlaces(const World& world, float alpha) {
    const CollisionMap* solids = world.solids() ? &*world.solids() : nullptr;
    std::vector<PhonePlace> places;
    for (const Caller& caller : world.callers()) {
        places.push_back(phonePlace(caller, solids, alpha));
    }
    return places;
}

MeshData buildPhoneMesh(std::span<const PhonePlace> places, GroundBox view) {
    MeshData mesh;
    if (view.max.y - view.min.y > kMaxPhoneViewHeight) {
        return mesh;
    }
    constexpr Vec2 kHalf{kPhoneWidth / 2.0F, kPhoneHeight / 2.0F};
    constexpr Vec2 kScreenHalf{kHalf.x - kSideFrame, kHalf.y - kEndFrame};
    for (const PhonePlace& place : places) {
        // A broken (NaN) place fails every comparison, so it is never in view.
        const GroundBox bounds{{place.head.x - kHalf.x, place.head.y - kHalf.y},
                               {place.head.x + kHalf.x, place.head.y + kHalf.y}};
        if (!overlaps(bounds, view)) {
            continue;
        }
        const BoxPlacement at{.position = place.head}; // not turned, so y is north
        const float bodyTop = place.bottom + kPhoneThickness;
        addBox(mesh, at, {{-kHalf.x, -kHalf.y}, kHalf, place.bottom, bodyTop}, kPhoneBody);
        addBox(mesh, at,
               {{-kScreenHalf.x, -kScreenHalf.y}, kScreenHalf, bodyTop, bodyTop + kScreenLift},
               kPhoneScreen);
    }
    return mesh;
}

} // namespace haganav::core
