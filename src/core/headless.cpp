#include "core/headless.hpp"

#include "core/cars.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/people/car_awareness.hpp"
#include "core/player.hpp"
#include "core/police/crime.hpp"
#include "core/police/orders.hpp"
#include "core/police/wanted.hpp"
#include "core/seek_route.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <string_view>

namespace haganav::core {

namespace {

// Escapes text for a JSON string. Our messages are plain ASCII, but quotes
// and backslashes must still be escaped.
std::string jsonEscape(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            out.push_back('\\');
        }
        out.push_back(c);
    }
    return out;
}

// JSON has no NaN or infinity. A broken position is written as null.
std::string jsonNumber(float value) {
    return std::isfinite(value) ? std::format("{:.3f}", value) : std::string("null");
}

// The on-foot part of the script. `t` is the frame within the cycle, and it
// is below kScriptOnFootFrames.
InputState onFootInput(std::uint64_t frame, std::uint64_t t) {
    constexpr std::uint64_t kLegFrames = std::uint64_t{2} * kSimHz; // one side of the square
    constexpr std::uint64_t kSquareFrames = 4 * kLegFrames;
    constexpr std::uint64_t kPushFrames = std::uint64_t{3} * kSimHz; // each way of the push
    static_assert((2 * kSquareFrames) + (2 * kPushFrames) == kScriptOnFootFrames,
                  "the parts on foot must fill the on-foot time exactly");
    // The four sides of the square, in order.
    constexpr std::array<Vec2, 4> kSquare{{
        {1.0F, 0.0F},  // east
        {0.0F, 1.0F},  // north
        {-1.0F, 0.0F}, // west
        {0.0F, -1.0F}, // south
    }};

    InputState input;
    if (t < 2 * kSquareFrames) {
        // The first square walks. The second one runs.
        input.move = kSquare.at((t / kLegFrames) % 4);
        input.run = t >= kSquareFrames;
    } else {
        // The push: run out one way, then come back. Each cycle pushes a
        // different way: north, west, south, then east. From most places,
        // at least one of them reaches a wall.
        const std::uint64_t way = ((frame / kScriptCycleFrames) + 1) % 4;
        const bool out = t - (2 * kSquareFrames) < kPushFrames;
        input.move = kSquare.at(out ? way : (way + 2) % 4); // + 2 is the opposite way
        input.run = true;
    }
    return input;
}

// The parked car whose center is closest to `point`, or std::nullopt if the
// world has none. It compares squared distances: they rank the cars the same
// way, and they need no square root. When two cars are equally close, the
// lower index wins, so the answer is always the same.
// It skips every traffic car and every police car. E ignores an active one,
// and an inactive one is not in the world at all.
std::optional<std::size_t> nearestCar(const World& world, Vec2 point) {
    std::optional<std::size_t> best;
    float bestSquared = 0.0F;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        const Vec2 car = world.carPosition(i);
        const float dx = car.x - point.x;
        const float dy = car.y - point.y;
        const float squared = (dx * dx) + (dy * dy);
        // The test for a parked car comes last, so it runs only for a car
        // that would be the best so far. Most cars never get that far.
        if ((!best || squared < bestSquared) && world.carIsParked(i)) {
            best = i;
            bestSquared = squared;
        }
    }
    return best;
}

// Where the seek runs to: along the shortest free way to a parked car. If
// no car has one, run straight at the nearest car anyway. That may end at a
// wall, but it may also reach a spot with a free way.
// std::nullopt if the world has no parked car.
std::optional<Vec2> seekPoint(const World& world, Vec2 from) {
    if (const std::optional<Vec2> point = nextSeekPoint(world, from)) {
        return point;
    }
    if (const std::optional<std::size_t> car = nearestCar(world, from)) {
        return world.carPosition(*car);
    }
    return std::nullopt;
}

// The seek: run to a parked car. The car's side stops the player, and there
// the car is in range. Press E as soon as any car is within kEnterRange.
// The game then puts the player in the closest car, which may be another
// one than the target.
InputState seekInput(const World& world) {
    InputState input;
    const Vec2 at = world.playerPosition();
    if (const std::optional<Vec2> target = seekPoint(world, at)) {
        const Vec2 toward{target->x - at.x, target->y - at.y};
        const float length = std::hypot(toward.x, toward.y);
        // "Greater than zero" is false for zero and for NaN. Then the player
        // stands still instead of dividing by zero.
        if (length > 0.0F) {
            input.move = {toward.x / length, toward.y / length};
        }
        input.run = true;
    }
    input.enterExit = world.touchesCar(at, kEnterRange);
    return input;
}

// One part of the drive: the pedals and the wheel to hold until the drive
// reaches `endFrame`.
struct DrivePart {
    std::uint64_t endFrame = 0; // counted from the start of the drive
    DriveInput drive;
};

// The drive, part by part. The designated initializers (.throttle = ...)
// name each field they set. A field left out keeps its default, 0.
constexpr std::array<DrivePart, 5> kDriveParts{{
    // 3 s of full throttle: about 24 m/s at the end.
    {.endFrame = std::uint64_t{3} * kSimHz, .drive = {.throttle = 1.0F}},
    // 1.5 s of a hard right turn at speed. The tires cannot hold it, so the
    // car slides a little.
    {.endFrame = std::uint64_t{9} * kSimHz / 2, .drive = {.throttle = 1.0F, .steer = 1.0F}},
    // 1 s of a handbrake turn, still right and with the gas down. The rear
    // swings out, and the car drifts: it slides sideways much faster.
    {.endFrame = std::uint64_t{11} * kSimHz / 2,
     .drive = {.throttle = 1.0F, .steer = 1.0F, .handbrake = 1.0F}},
    // 2.5 s of brake. It stops the car. Then the same pedal drives backward.
    {.endFrame = std::uint64_t{8} * kSimHz, .drive = {.brake = 1.0F}},
    // 2 s of gas with a hard left turn. The gas first stops the backward
    // roll, then drives forward.
    {.endFrame = kScriptDriveFrames, .drive = {.throttle = 1.0F, .steer = -1.0F}},
}};

// The pedals and the wheel at frame `t` of the drive.
DriveInput driveInput(std::uint64_t t) {
    for (const DrivePart& part : kDriveParts) {
        if (t < part.endFrame) {
            return part.drive;
        }
    }
    return {};
}

// The closest person the script can shoot at: within kScriptAimReach, and
// with nothing in the way. std::nullopt if there is none.
// When two people are equally close, the lower index wins, so the answer is
// always the same.
std::optional<Vec2> personToShoot(const World& world, Vec2 from) {
    std::optional<Vec2> best;
    float bestDistance = kScriptAimReach;
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        if (!world.pedestrianActive(i)) {
            continue;
        }
        const Vec2 person = world.pedestrianPosition(i);
        const float distance = std::hypot(person.x - from.x, person.y - from.y);
        // The line test comes last, because it is slow: it casts a ray. So it
        // runs only for a person who would be the best so far.
        if (distance < bestDistance && world.lineIsFree(from, person)) {
            best = person;
            bestDistance = distance;
        }
    }
    return best;
}

// The shoot part, on foot: fire, rest, and so on. The player stands still.
// `t` is the frame within the part. The aim is new in every frame, so it
// follows a person who runs away, and moves on when they die.
InputState shootInput(const World& world, std::uint64_t t) {
    constexpr std::uint64_t kFireFrames = kSimHz;
    constexpr std::uint64_t kRestFrames = kSimHz / 2;
    static_assert(kScriptShootFrames % (kFireFrames + kRestFrames) == 0,
                  "the last rest must end with the shoot part");

    InputState input;
    if (t % (kFireFrames + kRestFrames) < kFireFrames) {
        input.fire = true;
        // With nobody in view there is no aim point. Then the gun fires the
        // way the player faces.
        input.aimPoint = personToShoot(world, world.playerPosition());
    }
    return input;
}

} // namespace

InputState scriptedInput(std::uint64_t frame, const World& world) {
    constexpr std::uint64_t kDriveStart = kScriptOnFootFrames + kScriptSeekFrames;
    constexpr std::uint64_t kStopStart = kDriveStart + kScriptDriveFrames;
    static_assert(kStopStart + kScriptStopFrames + kScriptShootFrames == kScriptCycleFrames,
                  "the parts of the script must fill one cycle exactly");

    const std::uint64_t t = frame % kScriptCycleFrames; // the frame within this cycle
    const bool driving = world.playerCar().has_value();
    InputState input;
    if (t < kScriptOnFootFrames) {
        // A player still in a car gets no pedals here, so the car rolls to
        // a stop. The next stop part tries to get out again.
        input = onFootInput(frame, t);
    } else if (t < kStopStart) {
        if (!driving) {
            // The seek. It goes on into the drive part, so a player who
            // needs longer to reach a car still drives a little.
            input = seekInput(world);
        } else if (t >= kDriveStart) {
            input.drive = driveInput(t - kDriveStart);
        }
        // In a car before the drive starts: wait, with no pedal pressed.
    } else if (driving) {
        // The stop, or the shoot part with the player still in the car. With
        // both pedals down the brake wins, and it only brakes: it never
        // drives backward. So the car stops and stays put.
        input.drive = DriveInput{.throttle = 1.0F, .brake = 1.0F};
        input.enterExit = true;
    } else if (t >= kScriptShootStart) {
        input = shootInput(world, t - kScriptShootStart);
    }
    // On foot in the stop part: stand still. E now would get back in.

    // Zoom in, then out, once every few seconds.
    constexpr std::uint64_t kZoomPeriod = std::uint64_t{5} * kSimHz;
    if (frame % kZoomPeriod == 0) {
        input.zoom = ((frame / kZoomPeriod) % 2 == 0) ? 2.0F : -2.0F;
    }
    return input;
}

HeadlessReport runHeadless(World& world, std::uint64_t frames, const ExtraCheck& extraCheck,
                           bool requireContactAndDrive) {
    HeadlessReport report;
    report.framesRequested = frames;
    // Check the start before any step. The first step could push a player
    // out of a solid it started in, and then no later check would see it.
    for (const std::string& message : world.checkInvariants()) {
        report.violations.push_back(std::format("before frame 0: {}", message));
    }
    report.ok = report.violations.empty();
    // The loop runs only while all is well. So it stops after the first
    // broken frame, and never starts when the start itself is broken.
    for (std::uint64_t frame = 0; report.ok && frame < frames; ++frame) {
        // The script only reads the world, so the gun comes from here. A
        // shoot part fires about 40 shots, so one pack for the whole run would
        // be empty in the second cycle.
        if (frame % kScriptCycleFrames == kScriptShootStart && world.weapon().ammo < kAmmoPack) {
            world.giveWeapon(kAmmoPack);
        }
        world.update(scriptedInput(frame, world));
        ++report.framesRun;
        // In a car, the player's position is the car's center, so the wall
        // test would not mean "the player touches a wall".
        if (world.playerCar()) {
            ++report.driveFrames;
        } else if (world.touchesSolid(world.playerPosition(), kPlayerRadius + kWallContactMargin)) {
            ++report.wallContactFrames;
        }
        report.peakPedestrians = std::max(report.peakPedestrians, world.activePedestrianCount());
        report.peakTrafficCars = std::max(report.peakTrafficCars, world.activeTrafficCount());
        report.peakPoliceCars = std::max(report.peakPoliceCars, world.activePoliceCount());
        report.peakOfficers = std::max(report.peakOfficers, world.activeOfficerCount());
        const Wanted& wanted = world.wanted();
        report.peakWantedLevel = std::max(report.peakWantedLevel, wanted.level());
        report.chaseFrames += wanted.phase == ChasePhase::Chase ? 1 : 0;
        report.searchFrames += wanted.phase == ChasePhase::Search ? 1 : 0;
        auto broken = world.checkInvariants();
        // An empty std::function is "false", so this only runs when a check was given.
        if (extraCheck) {
            auto extra = extraCheck(world, frame);
            broken.insert(broken.end(), extra.begin(), extra.end());
        }
        if (!broken.empty()) {
            report.ok = false;
            for (auto& message : broken) {
                report.violations.push_back(std::format("frame {}: {}", frame, message));
            }
        }
    }
    if (report.ok && world.tick() != frames) {
        report.ok = false;
        report.violations.emplace_back("tick count does not match frames run");
    }
    // From the default start, the first script cycle reaches a wall, steals a
    // car and fires the gun. A full cycle with no contact means "not inside a
    // solid" was never really tested. A full cycle with no drive means the
    // cars were never really tested, and one with no shot means the same for
    // the gun. In a city with sidewalks, a full cycle with no pedestrian means
    // their rules were never really tested, and in a city with usable lanes, a
    // full cycle with no AI car means the same for the traffic. Any one of
    // them fails the run. The test scene has no sidewalks and no lanes.
    if (requireContactAndDrive && report.ok && report.framesRun >= kScriptCycleFrames) {
        if (report.wallContactFrames == 0) {
            report.violations.emplace_back(
                "the player never touched a solid in a full script cycle");
        }
        if (report.driveFrames == 0) {
            report.violations.emplace_back("the player never drove in a full script cycle");
        }
        if (world.hasSidewalks() && report.peakPedestrians == 0) {
            report.violations.emplace_back("no pedestrians in a full script cycle");
        }
        if (world.hasTrafficLanes() && report.peakTrafficCars == 0) {
            report.violations.emplace_back("no traffic in a full script cycle");
        }
        if (world.shotsFired() == 0) {
            report.violations.emplace_back("the player never fired in a full script cycle");
        }
        report.ok = report.violations.empty();
    }
    report.pedestrians = world.activePedestrianCount();
    report.trafficCars = world.activeTrafficCount();
    report.knockdowns = world.knockdowns();
    report.trafficContacts = world.trafficContactSteps();
    report.junctionTimeouts = world.junctionTimeouts();
    report.shotsFired = world.shotsFired();
    report.peopleHit = world.peopleHit();
    report.kills = world.kills();
    report.killsByAiCars = world.killsByAiCars();
    report.killsByPlayer = world.killsByPlayer();
    report.cash = world.cash();
    report.playerHealth = world.playerHealth().points;
    report.armor = world.armor().points;
    report.clinicVisits = world.clinicVisits();
    report.arrests = world.arrests();
    report.fines = world.wallet().paidInFines;
    report.crimes = world.crimeLog().total();
    report.crimesSeen = world.crimeLog().count(CrimeFate::Seen);
    report.crimesReported = world.crimeLog().callsLanded();
    report.crimesUnseen = world.crimeLog().count(CrimeFate::Unseen);
    report.callsStopped = world.calls().stopped();
    report.wantedLevel = world.wanted().level();
    report.chasesEscaped = world.chasesEscaped();
    report.policeCars = world.activePoliceCount();
    report.killsByPoliceCars = world.killsBy(HarmedBy::PoliceCar);
    report.officers = world.activeOfficerCount();
    report.officersKilled = world.officersKilled();
    report.finalCameraFocus = world.cameraFocus();
    report.finalPlayerPosition = world.playerPosition();
    report.finalCratePosition = world.cratePosition();
    return report;
}

std::string toJson(const HeadlessReport& report) {
    std::string violations;
    for (const auto& v : report.violations) {
        if (!violations.empty()) {
            violations += ",";
        }
        violations += "\"" + jsonEscape(v) + "\"";
    }
    const std::string crate = report.finalCratePosition
                                  ? std::format("[{},{}]", jsonNumber(report.finalCratePosition->x),
                                                jsonNumber(report.finalCratePosition->y))
                                  : std::string("null");
    return std::format(
        R"({{"ok":{},"frames_requested":{},"frames_run":{},)"
        R"("wall_contact_frames":{},"drive_frames":{},)"
        R"("pedestrians":{},"peak_pedestrians":{},)"
        R"("traffic_cars":{},"peak_traffic_cars":{},"knockdowns":{},)"
        R"("traffic_contacts":{},"junction_timeouts":{},"shots_fired":{},)"
        R"("people_hit":{},"kills":{},"kills_by_ai_cars":{},"kills_by_player":{},)"
        R"("cash":{},"player_health":{},"armor":{},)"
        R"("clinic_visits":{},"arrests":{},"fines":{},"crimes":{},"crimes_seen":{},)"
        R"("crimes_reported":{},"crimes_unseen":{},"calls_stopped":{},)"
        R"("wanted_level":{},"peak_wanted_level":{},"chase_frames":{},)"
        R"("search_frames":{},"chases_escaped":{},)"
        R"("police_cars":{},"peak_police_cars":{},"kills_by_police_cars":{},)"
        R"("officers":{},"peak_officers":{},"officers_killed":{},)"
        R"("camera":[{},{}],"player":[{},{}],"crate":{},"violations":[{}]}})",
        report.ok, report.framesRequested, report.framesRun, report.wallContactFrames,
        report.driveFrames, report.pedestrians, report.peakPedestrians, report.trafficCars,
        report.peakTrafficCars, report.knockdowns, report.trafficContacts, report.junctionTimeouts,
        report.shotsFired, report.peopleHit, report.kills, report.killsByAiCars,
        report.killsByPlayer, report.cash, jsonNumber(report.playerHealth),
        jsonNumber(report.armor), report.clinicVisits, report.arrests, report.fines, report.crimes,
        report.crimesSeen, report.crimesReported, report.crimesUnseen, report.callsStopped,
        report.wantedLevel, report.peakWantedLevel, report.chaseFrames, report.searchFrames,
        report.chasesEscaped, report.policeCars, report.peakPoliceCars, report.killsByPoliceCars,
        report.officers, report.peakOfficers, report.officersKilled,
        jsonNumber(report.finalCameraFocus.x), jsonNumber(report.finalCameraFocus.y),
        jsonNumber(report.finalPlayerPosition.x), jsonNumber(report.finalPlayerPosition.y), crate,
        violations);
}

} // namespace haganav::core
