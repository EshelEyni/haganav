#include "core/combat/cash.hpp"
#include "core/combat/clinic.hpp"
#include "core/hud/clinic_notice.hpp"
#include "core/input.hpp"
#include "core/math.hpp"
#include "core/text/bidi.hpp"
#include "core/text/label_font.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <optional>
#include <string>
#include <string_view>

using namespace haganav::core;

namespace {

// A Hebrew word as it is drawn from left to right: the last letter comes first.
std::string drawn(std::u32string_view word) {
    return encodeUtf8(std::u32string(word.rbegin(), word.rend()));
}

std::string wokeUpTitle() {
    return drawn(U"במרפאה") + " " + drawn(U"התעוררת");
}

// The player's health runs out in this step, so they lie on the ground after it.
void fall(World& world) {
    world.setPlayerHealth({.points = 0.0F});
    world.update({});
    REQUIRE(world.playerDownSteps() == 0);
}

// The player lies there for the whole time. The next step moves them.
void lieUntilMove(World& world) {
    fall(world);
    for (int i = 0; i < kPlayerDownSteps; ++i) {
        world.update({});
    }
    REQUIRE(world.playerDownSteps() == kPlayerDownSteps);
}

} // namespace

TEST_CASE("the view goes dark in the last 0.5 s before the move, and clears in 1 s") {
    // Written out, so a change of a time shows up here.
    REQUIRE(kPlayerDownSteps == 180);
    World world;
    world.update({});
    CHECK(clinicDarkness(world) == 0.0F);

    fall(world);
    for (int down = 0; down < 180; ++down) {
        CAPTURE(down);
        const float expected = down <= 150 ? 0.0F : static_cast<float>(down - 150) / 30.0F;
        CHECK(clinicDarkness(world) == doctest::Approx(expected));
        world.update({});
    }
    CHECK(clinicDarkness(world) == 1.0F); // the last step at the old place

    world.update({}); // the step of the move
    REQUIRE(world.clinicVisits() == 1);
    CHECK(clinicDarkness(world) == 1.0F);
    for (int since = 0; since < 90; ++since) {
        CAPTURE(since);
        const float expected = since >= 60 ? 0.0F : 1.0F - (static_cast<float>(since) / 60.0F);
        CHECK(clinicDarkness(world) == doctest::Approx(expected));
        world.update({});
    }
    CHECK(clinicDarkness(world) == 0.0F);
}

TEST_CASE("the camera jumps only while the view is fully dark") {
    World world;
    const Vec2 start = world.playerPosition();
    // Far enough from the start, so the jump back to it is a big one.
    world.placePlayer({start.x + 20.0F, start.y});
    lieUntilMove(world);
    const Vec2 before = world.cameraFocus();
    const float darkBefore = clinicDarkness(world);
    world.update({});
    const Vec2 after = world.cameraFocus();
    REQUIRE(std::hypot(after.x - before.x, after.y - before.y) > 10.0F);
    CHECK(darkBefore == 1.0F);
    CHECK(clinicDarkness(world) == 1.0F);
}

TEST_CASE("the view does not jump to clear when the player falls again at once") {
    World world;
    lieUntilMove(world);
    world.update({});
    world.update({});
    const float clearing = clinicDarkness(world);
    REQUIRE(clearing > 0.9F);
    world.setPlayerDownSteps(0);
    CHECK(clinicDarkness(world) == clearing);
    // And near the next move, the new fall counts.
    world.setPlayerDownSteps(kPlayerDownSteps);
    CHECK(clinicDarkness(world) == 1.0F);
}

TEST_CASE("the darkness never leaves 0 to 1") {
    World world;
    lieUntilMove(world);
    for (int i = 0; i < 2 * kClearSteps; ++i) {
        world.update({});
    }
    // The player falls again, long after the view cleared. The next move is
    // still far away too, so both times alone would give less than 0.
    fall(world);
    CHECK(clinicDarkness(world) == 0.0F);
    // The game never leaves the player down for longer than this.
    world.setPlayerDownSteps(kPlayerDownSteps + 10);
    CHECK(clinicDarkness(world) == 1.0F);
}

TEST_CASE("the notice says what happened and what it cost") {
    const ClinicNotice paid = makeClinicNotice(1240);
    CHECK(paid.title == wokeUpTitle());
    // The sign stands to the left of the number, as in every price.
    CHECK(paid.cost == "₪ 1,240 " + drawn(U"שילמת"));
    CHECK(labelFontCanDraw(paid.title));
    CHECK(labelFontCanDraw(paid.cost.value_or("")));
    CHECK(makeClinicNotice(40).cost == "₪ 40 " + drawn(U"שילמת"));
}

TEST_CASE("a clinic that took nothing gives no second line") {
    const ClinicNotice free = makeClinicNotice(0);
    CHECK(free.title == wokeUpTitle());
    CHECK_FALSE(free.cost);
}

TEST_CASE("an arrest shows neither the darkness nor the notice of the clinic") {
    World world;
    world.arrestPlayer();
    for (int i = 0; i < kArrestedSteps + 1; ++i) {
        CAPTURE(i);
        CHECK(clinicDarkness(world) == 0.0F);
        CHECK_FALSE(clinicNotice(world));
        world.update({});
    }
    REQUIRE(world.arrests() == 1);
    REQUIRE(world.lastWakeVisit()->kind == WakeKind::Station);
    CHECK(clinicDarkness(world) == 0.0F);
    CHECK_FALSE(clinicNotice(world));
}

TEST_CASE("the notice shows for 4 s from the step of the move") {
    World world;
    CHECK_FALSE(clinicNotice(world));
    lieUntilMove(world);
    CHECK_FALSE(clinicNotice(world)); // the move is still to come
    REQUIRE(world.cash() == kStartCash);
    world.update({});
    for (int i = 0; i < 4 * 60; ++i) {
        CAPTURE(i);
        const std::optional<ClinicNotice> notice = clinicNotice(world);
        REQUIRE(notice);
        CHECK(notice->title == wokeUpTitle());
        CHECK(notice->cost == "₪ 40 " + drawn(U"שילמת")); // 20% of 200
        world.update({});
    }
    CHECK_FALSE(clinicNotice(world));
}
