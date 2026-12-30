#include "core/world.hpp"

#include "core/camera_rig.hpp"
#include "core/car.hpp"
#include "core/fixed_timestep.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"
#include "core/player.hpp"
#include "core/spawn.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/traffic.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string_view>

namespace haganav::core {

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);

// Free camera pan speed. It grows with zoom distance, so panning feels the
// same at any zoom. Milestone 1 used the same value.
constexpr float kPanSpeedPerMeterOfDistance = 0.8F; // (m/s) per meter of distance

// The length of a velocity: the speed, in meters per second.
float speedOf(Vec2 velocity) {
    return std::hypot(velocity.x, velocity.y);
}

// The point inside the box [min, max] that is closest to p.
Vec2 clampToBox(Vec2 p, Vec2 min, Vec2 max) {
    return {std::clamp(p.x, min.x, max.x), std::clamp(p.y, min.y, max.y)};
}

// The test scene's version of CollisionMap::overlaps(): true if a circle
// touches a box, or reaches the walls at the edge of the test area.
// The test scene is small, so a plain loop over every box is fast enough.
bool touchesTestScene(std::span<const Building> buildings, Vec2 center, float radius) {
    if (!isFinite(center)) {
        return true;
    }
    if (!(radius > 0.0F)) {
        radius = 0.0F; // as in CollisionMap::overlaps(), NaN lands here too
    }
    if (std::abs(center.x) + radius >= kTestAreaHalfSize ||
        std::abs(center.y) + radius >= kTestAreaHalfSize) {
        return true;
    }
    return std::ranges::any_of(buildings, [center, radius](const Building& b) {
        const Vec2 half{b.size.x / 2.0F, b.size.y / 2.0F};
        // The point of the box closest to the center. The circle touches the
        // box exactly when that point is within one radius.
        const Vec2 nearest = clampToBox(center, {b.center.x - half.x, b.center.y - half.y},
                                        {b.center.x + half.x, b.center.y + half.y});
        return std::hypot(center.x - nearest.x, center.y - nearest.y) <= radius;
    });
}

// The test scene's version of CollisionMap::overlapsBox(): true if a turned
// box touches a building box, or reaches the walls at the edge of the test
// area.
bool boxTouchesTestScene(std::span<const Building> buildings, const TurnedBox& box) {
    const std::array<Vec2, 4> corners = boxCorners(box);
    // A box reaches farthest out at a corner, so it stays off the walls when
    // every corner does. Every compare with NaN is false, so a NaN corner is
    // never inside.
    const bool inside = std::ranges::all_of(corners, [](Vec2 c) {
        return std::abs(c.x) < kTestAreaHalfSize && std::abs(c.y) < kTestAreaHalfSize;
    });
    if (!inside) {
        return true;
    }
    return std::ranges::any_of(buildings, [&box](const Building& b) {
        return boxTouchesBox(box, TurnedBox{.center = b.center,
                                            .halfSize = {b.size.x / 2.0F, b.size.y / 2.0F},
                                            .heading = 0.0F});
    });
}

// How many of the cars in `pool` are in the world now.
std::size_t countActive(const Cars& cars, std::span<const std::size_t> pool) {
    return static_cast<std::size_t>(
        std::ranges::count_if(pool, [&cars](std::size_t i) { return cars.active(i); }));
}

} // namespace

std::vector<ParkedCar> makeTestCars() {
    constexpr float kNorth = std::numbers::pi_v<float> / 2.0F;
    constexpr float kWest = std::numbers::pi_v<float>;
    // Each car stands at the side of a street, its nose the way traffic
    // goes on that side. Israel drives on the right, so on the west side of
    // a north-south street the cars face south. A test proves that each car
    // is clear of every box.
    return {
        // West side of the middle street, about 7 m south-west of the start.
        ParkedCar{.center = {-5.5F, -5.0F}, .heading = -kNorth, .look = 1},
        // North side of the middle east-west street, facing west.
        ParkedCar{.center = {40.0F, 8.0F}, .heading = kWest, .look = 2},
        // South side of the same street, facing east.
        ParkedCar{.center = {-45.0F, -7.5F}, .heading = 0.0F, .look = 3},
        // East side of the middle street, facing north.
        ParkedCar{.center = {5.5F, 45.0F}, .heading = kNorth, .look = 4},
    };
}

std::vector<Building> makeTestScene() {
    // A small grid of blocks with streets between them. Sizes and heights
    // vary so the 2.5D camera shows depth.
    std::vector<Building> buildings;
    constexpr int kBlocks = 4;
    constexpr float kSpacing = 45.0F;
    constexpr float kOrigin = -kSpacing * (kBlocks - 1) / 2.0F;
    int index = 0;
    for (int row = 0; row < kBlocks; ++row) {
        for (int col = 0; col < kBlocks; ++col) {
            const float x = kOrigin + (static_cast<float>(col) * kSpacing);
            const float y = kOrigin + (static_cast<float>(row) * kSpacing);
            const float width = 18.0F + static_cast<float>((index * 7) % 13);
            const float depth = 16.0F + static_cast<float>((index * 5) % 11);
            const float height = 6.0F + static_cast<float>((index * 11) % 7) * 4.0F;
            buildings.push_back(Building{{x, y}, {width, depth}, height, index % 4});
            ++index;
        }
    }
    return buildings;
}

World::World() : buildings_(makeTestScene()) {
    for (const Building& b : buildings_) {
        physics_.addStaticBox(b.center, {b.size.x / 2.0F, b.size.y / 2.0F});
    }

    // Four walls around the test area keep the crate inside.
    constexpr float kEdge = kTestAreaHalfSize + (kTestWallThickness / 2.0F);
    constexpr float kLong = kTestAreaHalfSize + kTestWallThickness;
    constexpr float kHalfThick = kTestWallThickness / 2.0F;
    physics_.addStaticBox({0.0F, kEdge}, {kLong, kHalfThick});
    physics_.addStaticBox({0.0F, -kEdge}, {kLong, kHalfThick});
    physics_.addStaticBox({kEdge, 0.0F}, {kHalfThick, kLong});
    physics_.addStaticBox({-kEdge, 0.0F}, {kHalfThick, kLong});

    // A crate that bounces around the streets, so physics has work to do.
    // It starts in the street between the first two columns of blocks.
    crate_ = physics_.addDynamicBox({-45.0F, -90.0F}, crateHalfSize(), {9.0F, 13.0F}, 1.0F);
    previousCratePosition_ = cratePosition().value_or(Vec2{});

    cars_.add(physics_, makeTestCars());
    cars_.addTrafficPool(physics_, kMaxTrafficCars, areaMin_);
    addPlayer(kTestPlayerStart);
}

World::World(const CityMap& map, const CityProps& props)
    : areaMin_(map.city.boundsMin), areaMax_(map.city.boundsMax) {
    // The camera distance is not set here, so it keeps its default from
    // world.hpp. The city opens at the same close, straight-down view as play.

    // Buildings, solid props and the city edge become solid. Nothing moves
    // yet, so the static shapes go in first, as addStaticBody() asks.
    solids_ = makeCollisionMap(map, props);
    const CollisionMap& citySolids = *solids_; // it stays filled from here on
    colliders_ = addCityColliders(physics_, citySolids);

    // The player starts on the sidewalk closest to the city center (the map
    // origin, or as close as the bounds allow). The parked cars need to know
    // the spot first, so that the closest one to it is always there.
    const Vec2 center = clampToBox({0.0F, 0.0F}, areaMin_, areaMax_);
    std::optional<Vec2> start = findSpawnPoint(map, citySolids, center);

    // The parked cars stand along the curbs. They are the first bodies that
    // can move, so they come after every static shape.
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, citySolids, kCarHalfSize, kParkedCarSeed,
                        ParkingRules{.start = start.value_or(center)});
    cars_.add(physics_, parked);
    // The traffic pool comes after them. Its cars wait, turned off, at the
    // south-west corner. Nothing touches them there, and nothing draws them.
    // The traffic's lanes keep clear of the parked cars, and its paths keep
    // clear of the buildings and walls. It adds no bodies. The traffic keeps
    // the solid test. That is safe: a World can never move (its PhysicsWorld
    // cannot), and traffic_ is destroyed before solids_.
    cars_.addTrafficPool(physics_, kMaxTrafficCars, areaMin_);
    Traffic& traffic =
        traffic_.emplace(map, parked, cars_.trafficCars(),
                         [this](const TurnedBox& box) { return carTouchesSolid(box); });

    // Cars park in the road, not on the sidewalk, but check the start spot
    // anyway. With no free sidewalk spot nearby, the player starts at the
    // free spot closest to the center.
    if (!start || touchesCar(*start, kSpawnClearance)) {
        start = findFreeSpot(center, [this](Vec2 p) {
            return touchesSolid(p, kSpawnClearance) || touchesCar(p, kSpawnClearance);
        });
    }
    addPlayer(start.value_or(center));
    weaponSpots_ = placeWeaponSpots(map, citySolids, playerPosition_, kWeaponSpotSeed);
    clinicSpots_ = findWakeSpots(map, citySolids, playerPosition_, WakeKind::Clinic);
    stationSpots_ = findWakeSpots(map, citySolids, playerPosition_, WakeKind::Station);

    // The pedestrians come after them, so the bodies before them keep the ids
    // they had before pedestrians existed. Like the traffic pool, they wait
    // turned off at the south-west corner. The walk network is built once,
    // here. Its lines are cut at every solid, trunks and poles too.
    pedestrians_.emplace(physics_, buildWalkNetwork(map, citySolids), areaMin_);

    // The police cars come next, for the same reason. They wait at the same
    // corner. The test scene has no police.
    cars_.addPolicePool(physics_, kMaxPoliceCars, areaMin_);
    traffic.addPoliceSlots(cars_.policeCars());
    police_.emplace();
    // And their crews after them.
    officers_.emplace(physics_, areaMin_);
}

void World::standPlayer(Vec2 at) {
    // Move the body first, then turn it on. So it never shows up in the
    // physics world at its old spot, where the player got in.
    physics_.teleport(player_, at);
    physics_.setEnabled(player_, true);
    playerCar_.reset();
    playerPosition_ = physics_.position(player_);
    previousPlayerPosition_ = playerPosition_;
    playerWalk_ = WalkState{}; // standing still: the neutral pose
    previousPlayerWalk_ = playerWalk_;
    playerControlSpeed_ = 0.0F;
    pushMemory_ = PushMemory{}; // a fresh start: nothing has pushed it
}

void World::placePlayer(Vec2 at) {
    standPlayer(at);
    recentPlaces_.fill(playerPosition_); // nobody aims at the old place now
    if (!freeCamera_) {
        cameraFocus_ = clampToBox(playerPosition_, areaMin_, areaMax_);
        previousCameraFocus_ = cameraFocus_;
    }
}

bool World::touchesSolid(Vec2 center, float radius) const {
    if (solids_) {
        return solids_->overlaps(center, radius);
    }
    return touchesTestScene(buildings_, center, radius);
}

bool World::carTouchesSolid(const TurnedBox& box) const {
    if (solids_) {
        return solids_->overlapsBox(box, SolidFilter::CarBlockers);
    }
    return boxTouchesTestScene(buildings_, box);
}

void World::placeCar(std::size_t i, Vec2 at, float heading, Vec2 velocity) {
    cars_.place(physics_, i, at, heading, velocity);
}

void World::activateCar(std::size_t i, Vec2 at, float heading, std::uint32_t look) {
    cars_.activate(physics_, i, at, heading, look);
}

void World::deactivateCar(std::size_t i) {
    cars_.deactivate(physics_, i);
}

void World::setCarBodyOn(std::size_t i, bool on) {
    physics_.setEnabled(cars_.body(i), on);
}

std::optional<std::size_t> World::startTrafficCar(std::size_t edge, float station,
                                                  std::uint32_t seed) {
    if (!traffic_) {
        return std::nullopt; // the test scene has no traffic
    }
    return traffic_->startCar(physics_, cars_, edge, station, seed);
}

std::size_t World::activeTrafficCount() const {
    return countActive(cars_, cars_.trafficCars());
}

std::size_t World::activePoliceCount() const {
    return countActive(cars_, cars_.policeCars());
}

void World::placePedestrian(std::size_t i, Vec2 at) {
    // people() is const. This function and the next one change a pedestrian
    // from outside, so they check the pool themselves.
    if (!pedestrians_) {
        throw std::out_of_range("the test scene has no pedestrians");
    }
    pedestrians_->place(physics_, i, at);
}

void World::setPedestrianHealth(std::size_t i, const Health& health) {
    if (!pedestrians_) {
        throw std::out_of_range("the test scene has no pedestrians");
    }
    pedestrians_->setHealth(i, health);
}

const Pedestrians& World::people() const {
    if (!pedestrians_) {
        throw std::out_of_range("the test scene has no pedestrians");
    }
    return *pedestrians_;
}

std::optional<TurnedBox> World::playerCarBox() const {
    if (!playerCar_) {
        return std::nullopt;
    }
    return TurnedBox{cars_.position(*playerCar_), kCarHalfSize, cars_.heading(*playerCar_)};
}

std::optional<Pedestrians::PlayerCar> World::movingPlayerCar() const {
    if (!playerCar_) {
        return std::nullopt;
    }
    // The speed comes from the distance moved in the last step, as in the
    // car checks. A car that hit something may have lost its velocity by
    // the end of the step, but it still moved, and pushed, during it.
    const Vec2 from = cars_.previousPosition(*playerCar_);
    const Vec2 to = cars_.position(*playerCar_);
    const Vec2 velocity{(to.x - from.x) / kStep, (to.y - from.y) / kStep};
    if (!(speedOf(velocity) > kCarStopSpeed)) {
        return std::nullopt; // it stood still, so it pushed nobody
    }
    return Pedestrians::PlayerCar{.box = {to, kCarHalfSize, cars_.heading(*playerCar_)},
                                  .body = cars_.body(*playerCar_)};
}

bool World::insideArea(Vec2 p) const {
    return p.x >= areaMin_.x && p.x <= areaMax_.x && p.y >= areaMin_.y && p.y <= areaMax_.y;
}

// The sweep must start below walking speed, or a walker could still sink
// into walls. static_assert checks this when the code compiles, so a change
// to a speed or to the factor that breaks it cannot even build.
static_assert(kWalkSpeed * kStep > kPlayerSafetyFactor * kPlayerRadius,
              "Box2D must sweep the player at walking speed");

void World::addPlayer(Vec2 start) {
    player_ = physics_.addDynamicCircle(start, kPlayerRadius, kPlayerDensity);
    // Always true: the body was just made in this world, and the factor is a
    // fixed, valid number.
    physics_.setSafetyFactor(player_, kPlayerSafetyFactor);
    playerPosition_ = physics_.position(player_);
    previousPlayerPosition_ = playerPosition_;
    recentPlaces_.fill(playerPosition_);
    cameraFocus_ = clampToBox(playerPosition_, areaMin_, areaMax_);
    previousCameraFocus_ = cameraFocus_;
}

void World::update(const InputState& input) {
    if (playerOut_ && playerOut_->steps >= maxStepsOut(playerOut_->goesTo)) {
        wakeUp(playerOut_->goesTo); // before all else, so the whole step sees the new place
    }
    previousCameraFocus_ = cameraFocus_;
    previousCameraDistance_ = cameraDistance_;
    previousCratePosition_ = cratePosition().value_or(Vec2{});
    previousPlayerPosition_ = playerPosition_;
    previousPlayerFacing_ = playerFacing_;
    previousPlayerWalk_ = playerWalk_;

    if (input.toggleFreeCamera) {
        freeCamera_ = !freeCamera_;
    }
    // The wheel sets the base distance. The speed zoom is added on top of
    // it after the physics step. So a notch of the wheel still acts at
    // once, even at speed.
    cameraBaseDistance_ = applyZoom(cameraBaseDistance_, input.zoom);

    // From here on, the player can do things that are a crime.
    crimes_.clear();
    // In free camera the keys move the camera, so the player gets no move,
    // no drive input and no E. A player who is out gets none of them either.
    if (input.enterExit && playerHasControl()) {
        if (playerCar_) {
            getOut(*playerCar_);
        } else {
            getIn();
        }
    }
    if (playerOut_) {
        // Both pedals: the car brakes to a stop, and it does not reverse.
        stepMovers({}, false, {.throttle = 1.0F, .brake = 1.0F});
    } else if (freeCamera_) {
        stepMovers({}, false, {});
    } else {
        stepMovers(input.move, input.run, input.drive);
    }
    turnAndFire(input);
    removeDead();
    pickUpCash();
    if (input.buy && playerHasControl()) {
        buyAtSpot();
    }
    if (input.buyArmor && playerHasControl()) {
        buyArmorAtSpot();
    }
    enforceLaw();

    // The driven car's velocity after the step. On foot and in free camera
    // it counts as zero. The camera then aims right at the player, and the
    // zoom glides back to the base distance.
    Vec2 carVelocity{};
    if (playerCar_ && !freeCamera_) {
        carVelocity = cars_.velocity(physics_, *playerCar_);
    }
    zoomSpeed_ = followZoomSpeed(zoomSpeed_, speedOf(carVelocity), kStep);
    cameraDistance_ = speedZoomDistance(cameraBaseDistance_, zoomSpeed_);

    if (freeCamera_) {
        // clampMove() keeps a diagonal pan as fast as a straight one.
        const Vec2 pan = clampMove(input.move);
        const float speed = cameraDistance_ * kPanSpeedPerMeterOfDistance;
        cameraFocus_ = {cameraFocus_.x + (pan.x * speed * kStep),
                        cameraFocus_.y + (pan.y * speed * kStep)};
    } else {
        cameraFocus_ = followFocus(cameraFocus_, leadFocus(playerPosition_, carVelocity), kStep);
    }
    // The player stays inside the area, but the look-ahead can point past
    // its edge. The clamp keeps the camera inside. It also guards the free
    // camera and any float rounding.
    cameraFocus_ = clampToBox(cameraFocus_, areaMin_, areaMax_);
    ++tick_;
}

void World::stepMovers(Vec2 walk, bool run, DriveInput drive) {
    // --- Before the physics step: every mover gets its velocity. ---

    // The list of every car with a driver in this step: the player's car,
    // and each AI car.
    std::vector<Cars::Driver> drivers;
    // How fast the player goes before anything can hit them (see hurtPlayer()).
    // On foot, read it before the controls change it. A player whom a car
    // pushes along then moves at the car's speed, so the push is not a new hit.
    Vec2 velocityBefore = physics_.velocity(player_);
    if (playerCar_) {
        drivers.push_back({.car = *playerCar_, .input = drive});
    } else {
        controlPlayer(walk, run);
    }
    driveTraffic(drivers);
    // Nobody drives the other cars, so each awake one gets its parking brake.
    cars_.beforeStep(physics_, kStep, drivers);
    if (playerCar_) {
        velocityBefore = cars_.velocity(physics_, *playerCar_);
    }
    // The cars that move in this step, with the velocities they just got.
    // A sleeping car stands still, so the pedestrians and the player on foot
    // need only these. It is a copy, because afterStep() changes the list.
    const std::span<const std::size_t> awake = cars_.awakeCars();
    const std::vector<std::size_t> moving(awake.begin(), awake.end());
    std::vector<CarView> carViews = viewCars(moving);
    // The officers first: limitPeople() runs inside movePedestrians(), and it
    // must know what everyone on foot wants.
    moveOfficers();
    movePedestrians(carViews);
    // A body may push the player at any moment in the step. So look for
    // pushers both before and after the step, each with its own speeds.
    // In a car the player has no body, so nothing pushes it.
    const float pushBefore =
        playerCar_ ? 0.0F
                   : fastestPusher(previousPlayerPosition_, playerControlSpeed_, movingBodies());

    // --- The physics step: Box2D moves everything at once. ---
    physics_.step(kStep);

    // --- After the physics step: each mover reads where it went. ---
    // The order of these two matters. afterStep() moves a car out of a wall
    // it sank into, and that can move it into a person on its other side.
    // stopCarsAtPeople() then stops it at them. The other way around, nothing
    // would look at the people after the car was moved out of the wall.
    cars_.afterStep(physics_);
    stopCarsAtPeople();
    // Where each car went, but with the velocity it had in the step. It hit
    // anyone at that speed. Box2D may have slowed it in the hit.
    for (std::size_t k = 0; k < moving.size(); ++k) {
        carViews[k].box = {cars_.position(moving[k]), kCarHalfSize, cars_.heading(moving[k])};
    }
    if (pedestrians_) {
        pedestrians_->afterStep(physics_, carViews, kStep);
        // Who the moving player's car touches now. Other cars may sink into
        // them for a short while (see kPlayerHitExcuseSteps).
        pedestrians_->notePlayerCar(physics_, movingPlayerCar());
    }
    if (officers_) {
        officers_->afterStep(physics_, carViews, kStep);
        officers_->notePlayerCar(physics_, movingPlayerCar());
    }
    if (traffic_) {
        // Everyone as the step left them. The pedestrians and officers just
        // read their new places above. The player reads theirs only below, so take it
        // from the body. In a car, the car stands for the player.
        TrafficSurroundings after = trafficSurroundings();
        after.player.position = physics_.position(player_);
        after.player.velocity = physics_.velocity(player_);
        traffic_->afterStep(physics_, cars_, after);
    }
    if (playerCar_) {
        ridePlayer(*playerCar_);
    } else {
        walkPlayer(pushBefore);
    }
    // Before hurtPlayer(). A player whom the crash itself knocks out still
    // did it.
    noteKnockdowns();
    noteCarBlow(velocityBefore);
    hurtPlayer(carViews, velocityBefore);
}

void World::stopCarsAtPeople() {
    std::vector<Cars::Person> people;
    const auto addAll = [&people](const std::vector<Vec2>& places) {
        for (const Vec2 at : places) {
            people.push_back({.center = at, .radius = kPedestrianRadius});
        }
    };
    if (pedestrians_) {
        addAll(pedestrians_->bodyPlaces(physics_));
    }
    if (officers_) {
        addAll(officers_->bodyPlaces(physics_));
    }
    // The player in a car is that car, so only the player on foot counts.
    if (!playerCar_) {
        people.push_back({.center = physics_.position(player_), .radius = kPlayerRadius});
    }
    cars_.stopAtPeople(physics_, people);
}

void World::driveTraffic(std::vector<Cars::Driver>& drivers) {
    if (!traffic_) {
        return; // the test scene has no traffic
    }
    // Cars appear and leave around the camera focus, the center of the
    // view (see SpawnView), as people do. Trunks and poles do not stop a
    // car, so a new car may stand over one.
    const auto touchesSolid = [this](const TurnedBox& box) { return carTouchesSolid(box); };
    const SpawnView view{cameraFocus_, cameraDistance_};
    const TrafficSurroundings around = trafficSurroundings();
    // During a chase no new patrol comes. The ones in the streets drive on.
    if (police_ && wanted_.phase == ChasePhase::None) {
        police_->keepPatrols(physics_, cars_, *traffic_, view, around, touchesSolid);
    }
    traffic_->beforeStep(physics_, cars_, view, around, touchesSolid, drivers);
}

TrafficSurroundings World::trafficSurroundings() const {
    TrafficSurroundings around;
    // The player's body is off in a car, so the car gives the velocity.
    const Vec2 playerVelocity =
        playerCar_ ? cars_.velocity(physics_, *playerCar_) : physics_.velocity(player_);
    around.player = {
        .position = playerPosition_, .velocity = playerVelocity, .radius = kPlayerRadius};
    around.playerCar = playerCar_;
    // `auto` for the parameter makes this a template: it works for any pool with
    // these functions. The AI cars treat an officer as any other person on foot.
    const auto addActive = [&around](const auto& pool) {
        for (std::size_t i = 0; i < pool.count(); ++i) {
            if (!pool.active(i)) {
                continue;
            }
            // How far the person really moved in the last step, over the step's
            // length. A person who just appeared has not moved yet: 0.
            const Vec2 at = pool.position(i);
            const Vec2 before = pool.previousPosition(i);
            around.pedestrians.push_back(
                {.position = at,
                 .velocity = {(at.x - before.x) / kStep, (at.y - before.y) / kStep},
                 .radius = kPedestrianRadius,
                 .hitByPlayer = pool.hitByPlayer(i)});
        }
    };
    if (pedestrians_) {
        addActive(*pedestrians_);
    }
    if (officers_) {
        addActive(*officers_);
    }
    return around;
}

std::vector<CarView> World::viewCars(std::span<const std::size_t> moving) const {
    const auto driverOf = [this](std::size_t i) {
        if (playerCar_ == i) {
            return HarmedBy::Player;
        }
        if (cars_.isPolice(i)) {
            return HarmedBy::PoliceCar;
        }
        // An inactive pool car is never in `moving`: its body is off.
        return cars_.isTraffic(i) ? HarmedBy::AiCar : HarmedBy::LooseCar;
    };
    std::vector<CarView> views;
    views.reserve(moving.size());
    for (const std::size_t i : moving) {
        views.push_back({.box = {cars_.position(i), kCarHalfSize, cars_.heading(i)},
                         .velocity = cars_.velocity(physics_, i),
                         .turnRate = physics_.angularVelocity(cars_.body(i)),
                         .driver = driverOf(i)});
    }
    return views;
}

void World::movePedestrians(std::span<const CarView> cars) {
    if (!pedestrians_) {
        return; // the test scene has no pedestrians
    }
    // People appear and leave around the camera focus, the center of the
    // view (see SpawnView). The spot for a new person must be clear of
    // solids, cars, officers and the player on foot. The player in a car is
    // the car, and touchesCar() covers it.
    const auto blocked = [this](Vec2 center, float radius) {
        const bool touchesPlayer =
            !playerCar_ && std::hypot(center.x - playerPosition_.x, center.y - playerPosition_.y) <=
                               radius + kPlayerRadius;
        return touchesPlayer || touchesSolid(center, radius) || touchesCar(center, radius) ||
               (officers_ && officers_->touches(center, radius));
    };
    const auto limit = [this](std::span<const Vec2> centers, std::span<Vec2> velocities) {
        limitPeople(centers, velocities);
    };
    // The player on foot may make people step aside. controlPlayer() just
    // set the body's velocity for this step. A player in a car is that car,
    // and `cars` holds it.
    std::optional<Threat> player;
    if (!playerCar_) {
        player = Threat{.position = playerPosition_,
                        .velocity = physics_.velocity(player_),
                        .radius = kPlayerRadius};
    }
    const auto carTouches = [this](const TurnedBox& box) { return cars_.touchesBox(box); };
    const Pedestrians::Lookout lookout{.cars = cars, .player = player, .carTouches = carTouches};
    pedestrians_->beforeStep(physics_, SpawnView{cameraFocus_, cameraDistance_}, blocked, limit,
                             lookout, kStep);
}

void World::limitPeople(std::span<const Vec2> centers, std::span<Vec2> velocities) {
    const std::size_t count = std::min(centers.size(), velocities.size());
    std::vector<Cars::Person> people;
    people.reserve(count + 1 + activeOfficerCount());
    for (std::size_t k = 0; k < count; ++k) {
        people.push_back(
            {.center = centers[k], .radius = kPedestrianRadius, .velocity = velocities[k]});
    }
    // The player on foot is one of the people here (#239). With a limit of
    // its own, the player's limit knew nothing of the pedestrians, and
    // theirs knew nothing of the player. So the player could walk into the
    // back of a person at a car's nose and push the car along through them:
    // 4 m in 5 s in a test. And a person who walked into the player at a
    // car's nose pushed the car through the player. In one limit, whoever
    // leans on the car stops the other, big or small.
    // controlPlayer() already set the body's velocity, so the brains saw it.
    // This limit can only slow it down. The solids are the same as there:
    // nothing has moved since.
    std::vector<NearSolid> solids;
    const std::size_t player = people.size(); // the player's index, if on foot
    if (!playerCar_) {
        solids = physics_.solidsNear(playerPosition_, kPlayerRadius, kSolidLookout);
        people.push_back({.center = playerPosition_,
                          .radius = kPlayerRadius,
                          .velocity = physics_.velocity(player_),
                          .solids = solids});
    }
    // The officers come after the player. They run at the car the player sits in.
    // So they need the solids too: without them, a slide along a wall takes an
    // officer into the car where the gap between the two closes up (#225).
    const std::size_t firstOfficer = people.size();
    std::vector<std::vector<NearSolid>> officerSolids;
    // Each span below looks into one of these lists. If the outer vector has to
    // grow, it moves the lists, and a moved list keeps its elements where they
    // are. So the spans stay good.
    for (std::size_t i = 0; officers_ && i < officers_->count(); ++i) {
        if (officers_->active(i)) {
            const Vec2 at = officers_->position(i);
            officerSolids.push_back(physics_.solidsNear(at, kPedestrianRadius, kSolidLookout));
            people.push_back({.center = at,
                              .radius = kPedestrianRadius,
                              .velocity = officers_->control(i),
                              .solids = officerSolids.back()});
        }
    }
    cars_.limitApproaches(people, kStep);
    for (std::size_t k = 0; k < count; ++k) {
        velocities[k] = people[k].velocity;
    }
    if (!playerCar_) {
        const Vec2 control = people[player].velocity;
        physics_.setVelocity(player_, control);
        playerControlSpeed_ = speedOf(control);
    }
    std::size_t next = firstOfficer;
    for (std::size_t i = 0; officers_ && i < officers_->count(); ++i) {
        if (officers_->active(i)) {
            officers_->setControl(physics_, i, people[next++].velocity);
        }
    }
}

void World::controlPlayer(Vec2 walk, bool run) {
    // Speed up or slow down toward the velocity the input asks for. Start
    // from the body's real velocity, not the one we asked for last step.
    // When a wall stops the player, Box2D removes the speed into the wall,
    // so the player does not keep pressing on it at full speed.
    const Vec2 wanted = targetVelocity(walk, run);
    // A person cannot push a car, so the player stops at a car's side as at
    // a wall. Box2D alone would let the player shove it. The controls change
    // the player's speed so fast that they push with about 22 kN, and the
    // parking brake holds about 12 kN (1200 kg at 10 m/s per second). In a
    // test without this, the player walked a parked car 14 m in 3 s.
    // The limit also needs the solids next to the player. Box2D slides the
    // player along a wall it touches, and that slide can turn it into a car
    // that stands where the gap between them closes up (#225). Making the
    // player a Box2D bullet would not stop that: Box2D never sweeps a bullet
    // against another bullet, and every car is one.
    // This limit knows only cars and solids. In a city, limitPeople() then
    // adds everyone else on foot, so the player cannot push a car through them.
    const std::vector<NearSolid> solids =
        physics_.solidsNear(playerPosition_, kPlayerRadius, kSolidLookout);
    const Vec2 control = cars_.limitApproach(
        playerPosition_, kPlayerRadius, approachVelocity(physics_.velocity(player_), wanted, kStep),
        kStep, solids);
    physics_.setVelocity(player_, control);
    playerControlSpeed_ = speedOf(control);
}

void World::walkPlayer(float pushBefore) {
    playerPosition_ = physics_.position(player_);
    const float pushAfter =
        fastestPusher(playerPosition_, speedOf(physics_.velocity(player_)), movingBodies());
    pushMemory_ = rememberPush(pushMemory_, std::max(pushBefore, pushAfter), playerControlSpeed_);
    // The walk cycle moves by how far the body really went. Against a wall
    // the body stays put, so the legs stop too.
    const Vec2 moved{playerPosition_.x - previousPlayerPosition_.x,
                     playerPosition_.y - previousPlayerPosition_.y};
    playerWalk_ = advanceWalk(playerWalk_, std::hypot(moved.x, moved.y), kStep);
}

void World::ridePlayer(std::size_t car) {
    // The player rides along. The previous values come from the car too, so
    // the renderer glides with the car. On the step the player got in, the
    // car's previous place is where it stood, so the view jumps from the
    // sidewalk into the car at once, with no glide.
    playerPosition_ = cars_.position(car);
    previousPlayerPosition_ = cars_.previousPosition(car);
    playerFacing_ = cars_.heading(car);
    previousPlayerFacing_ = cars_.previousHeading(car);
    // The player's own body is out of the physics world, so nothing pushes
    // it and its controls ask for nothing.
    playerControlSpeed_ = 0.0F;
    pushMemory_ = PushMemory{};
}

void World::getIn() {
    // Only a car with no driver: a parked car, or one the player left. An
    // active traffic car always has its AI driver, so E ignores it. The
    // player can never take a police car, not even an empty one.
    const std::optional<std::size_t> car =
        cars_.nearest(playerPosition_, kEnterRange, Cars::Find::NoAiDriver);
    if (!car) {
        return; // no car is near: E does nothing
    }
    // The body leaves the physics world, so the car does not hit it. It
    // waits, turned off, at the spot where the player got in.
    physics_.setEnabled(player_, false);
    playerCar_ = car;
    playerWalk_ = WalkState{}; // sitting: the neutral pose
    previousPlayerWalk_ = playerWalk_;
    noteStolenCar(*car);
}

void World::getOut(std::size_t car) {
    // Written as "not slower" on purpose: a NaN speed keeps the player in.
    if (!(cars_.speed(physics_, car) < kMaxExitSpeed)) {
        return; // too fast: the player must brake first
    }
    const std::optional<Vec2> spot = findExitSpot(car);
    if (!spot) {
        return; // boxed in: the player stays in the car
    }
    // standPlayer() sets the previous position too. So the jump from the
    // car's center to the door does not look like a run to the speed check.
    const float heading = cars_.heading(car);
    standPlayer(*spot);
    playerFacing_ = heading;
    previousPlayerFacing_ = heading;
}

bool World::spotTaken(Vec2 p) const {
    // A person on the spot counts too. Box2D would push them apart, and
    // the player would land on top of someone.
    return touchesSolid(p, kSpawnClearance) || touchesCar(p, kSpawnClearance) ||
           touchesPerson(p, kSpawnClearance);
}

bool World::touchesPerson(Vec2 center, float radius) const {
    return (pedestrians_ && pedestrians_->touches(center, radius)) ||
           (officers_ && officers_->touches(center, radius));
}

std::optional<Vec2> World::findExitSpot(std::size_t i) const {
    const auto blocked = [this](Vec2 p) { return spotTaken(p); };
    const std::array<Vec2, 2> doors =
        exitSpots(TurnedBox{cars_.position(i), kCarHalfSize, cars_.heading(i)}, kSpawnClearance);
    for (const Vec2 door : doors) {
        if (!blocked(door)) {
            return door;
        }
    }
    // Both doors are blocked, by a wall or another car. Search outward
    // from the driver's door.
    return findFreeSpot(doors[0], blocked);
}

void World::placeCamera(Vec2 focus, float distance) {
    cameraFocus_ = clampToBox(focus, areaMin_, areaMax_);
    cameraBaseDistance_ = std::clamp(distance, kCameraMinDistance, kCameraMaxDistance);
    zoomSpeed_ = 0.0F;
    cameraDistance_ = cameraBaseDistance_;
    previousCameraFocus_ = cameraFocus_;
    previousCameraDistance_ = cameraDistance_;
}

StartCameraClamps placeStartCamera(World& world, std::optional<Vec2> lookAt,
                                   std::optional<float> height) {
    StartCameraClamps clamps;
    if (!lookAt && !height) {
        return clamps; // the normal start
    }
    // value_or() keeps the world's own start for the option that was not given.
    world.placeCamera(lookAt.value_or(world.cameraFocus()),
                      height.value_or(world.cameraDistance()));
    // The free camera stays on the asked place until a key pans it.
    // --camera-height alone only zooms, so the camera still follows the player.
    if (lookAt) {
        world.setFreeCamera(true);
    }
    // Exact == is right here. std::clamp returns its input unchanged when it
    // is in range, so any difference means the value really was clamped.
    const Vec2 focus = world.cameraFocus();
    if (lookAt && (focus.x != lookAt->x || focus.y != lookAt->y)) {
        clamps.focus = focus;
    }
    if (height && world.cameraDistance() != *height) {
        clamps.height = world.cameraDistance();
    }
    return clamps;
}

std::optional<Vec2> World::cratePosition() const {
    if (!crate_) {
        return std::nullopt;
    }
    return physics_.position(*crate_);
}

void World::placeCrate(Vec2 at, Vec2 velocity) {
    if (!crate_) {
        return;
    }
    physics_.teleport(*crate_, at);
    physics_.setVelocity(*crate_, velocity);
    previousCratePosition_ = physics_.position(*crate_);
}

std::vector<MovingBody> World::movingBodies() const {
    std::vector<MovingBody> bodies;
    if (crate_) {
        // The circle around the square crate reaches its corners. The crate
        // can spin, and then its corners move a little faster than its
        // center. That does not matter here. The crate weighs 4 kg and the
        // player about 160 kg, so a crate hit gives the player only a small
        // part of the crate's speed, far less than the allowance.
        const Vec2 half = crateHalfSize();
        bodies.push_back(MovingBody{physics_.position(*crate_), std::hypot(half.x, half.y),
                                    speedOf(physics_.velocity(*crate_))});
    }
    cars_.addPushers(physics_, bodies);
    // A person who bumps into the player pushes too. People are slow and
    // lighter than the player, so their push is small.
    if (pedestrians_) {
        pedestrians_->addPushers(physics_, bodies);
    }
    if (officers_) {
        officers_->addPushers(physics_, bodies);
    }
    return bodies;
}

void World::checkCars(std::vector<std::string>& broken) const {
    // The car's box made smaller on every side. Box2D lets a car rest a
    // little into a wall, as it does the player. Any deeper means the car
    // got inside a solid. Trunks and poles do not count: a car drives
    // through them (see carTouchesSolid()).
    constexpr Vec2 kInnerHalfSize{kCarHalfSize.x - kSolidOverlapTolerance,
                                  kCarHalfSize.y - kSolidOverlapTolerance};
    // The message names the car. It is built only for a broken rule: a
    // string costs a memory allocation, and there are thousands of cars.
    const auto report = [&broken](std::size_t i, std::string_view rule) {
        broken.push_back("car " + std::to_string(i) + " " + std::string(rule));
    };
    for (std::size_t i = 0; i < cars_.count(); ++i) {
        const bool lost = !insideArea(cars_.position(i)) || !std::isfinite(cars_.heading(i));
        // A city has thousands of cars, and most of them sleep. A car that
        // did not move cannot have moved into a wall or gone too fast. Its
        // last check still holds, so skip the slower tests.
        if (!lost && !cars_.moved(i)) {
            continue;
        }
        // An inactive car is out of the world. It waits, turned off, in its
        // pool, so none of these rules apply to it. This test comes
        // after the cheap ones above, so the thousands of sleeping cars
        // never get here, and the check costs them nothing.
        if (!cars_.active(i)) {
            continue;
        }
        if (lost) {
            report(i, "is outside the area or not finite");
            continue;
        }
        if (carTouchesSolid({cars_.position(i), kInnerHalfSize, cars_.heading(i)})) {
            report(i, "is inside a solid");
        }
        // As for the player, the speed comes from the distance moved.
        if (carFasterThanTopSpeed(cars_.previousPosition(i), cars_.position(i))) {
            report(i, "moves faster than top speed");
        }
    }
    // Only the body of a pool car is ever turned off or on, so only the two
    // pools need this check. A parked car is always active, and nothing turns
    // its body off. Asking Box2D about all 3000 parked cars in every step made a
    // headless run about 15% slower.
    for (const std::span<const std::size_t> pool : {cars_.trafficCars(), cars_.policeCars()}) {
        for (const std::size_t i : pool) {
            if (const std::optional<std::string_view> problem = cars_.bodyProblem(physics_, i)) {
                report(i, *problem);
            }
        }
    }
    // The pool has kMaxPoliceCars slots, so this only breaks if the pool
    // grows by mistake.
    if (activePoliceCount() > kMaxPoliceCars) {
        broken.emplace_back("more than kMaxPoliceCars police cars are active");
    }
    // No car may sink into a person. Every car is a Box2D bullet, so a fast
    // car stops at a person's side, the way it stops at a wall. The player in
    // a car has no body in the physics world, so only the player on foot
    // counts. Written as "not within" on purpose: a NaN depth is reported.
    if (!playerCar_ &&
        !(cars_.overlapDepth(playerPosition_, kPlayerRadius) <= kCarOverlapTolerance)) {
        broken.emplace_back("a car sinks into the player");
    }
}

void World::checkTraffic(std::vector<std::string>& broken) const {
    // The pool has kMaxTrafficCars slots, so this only breaks if the pool
    // grows by mistake.
    if (activeTrafficCount() > kMaxTrafficCars) {
        broken.emplace_back("more than kMaxTrafficCars AI cars are active");
    }
    if (!traffic_) {
        return; // the test scene has no traffic
    }
    // The message names the car by its index, as checkCars() does.
    const auto report = [&broken](std::size_t i, std::string_view rule) {
        broken.push_back("AI car " + std::to_string(i) + " " + std::string(rule));
    };
    // A patrol is an AI car like any other, so the same rules hold for it. The
    // traffic has no say over a police car without an agent.
    const auto checkCar = [this, &report](std::size_t i) {
        if (traffic_->pastDespawn(cars_, i)) {
            report(i, "is past the despawn ring");
        }
        if (traffic_->leftLane(i)) {
            report(i, "left its lane");
        }
    };
    for (const std::size_t i : cars_.trafficCars()) {
        checkCar(i);
    }
    for (const std::size_t i : cars_.policeCars()) {
        if (traffic_->drives(i)) {
            checkCar(i);
        }
    }
    // No AI car runs into another (#199). A crash the player started is
    // excused (see kCrashExcuseSteps).
    for (const auto& [a, b] : traffic_->crashes()) {
        broken.push_back("AI cars " + std::to_string(a) + " and " + std::to_string(b) + " crashed");
    }
}

void World::checkPedestrians(std::vector<std::string>& broken) const {
    if (!pedestrians_) {
        return; // the test scene has no pedestrians
    }
    const Pedestrians& people = *pedestrians_;
    if (people.activeCount() > kMaxPedestrians) {
        broken.emplace_back("more than kMaxPedestrians pedestrians are active");
    }
    // The message names the person. As in checkCars(), it is built only for
    // a broken rule, because a string costs a memory allocation.
    const auto report = [&broken](std::size_t i, std::string_view rule) {
        broken.push_back("pedestrian " + std::to_string(i) + " " + std::string(rule));
    };
    // Every person in the world and where they are, for the car check at
    // the end.
    std::vector<PersonOnStreet> inWorld;
    for (std::size_t i = 0; i < people.count(); ++i) {
        if (const std::optional<std::string_view> problem = people.bodyProblem(physics_, i)) {
            report(i, *problem);
        }
        if (!people.active(i)) {
            continue; // out of the world: none of the rules below apply
        }
        const Vec2 at = people.position(i);
        if (!insideArea(at)) {
            report(i, "is outside the area or not finite");
            continue;
        }
        inWorld.push_back({.slot = i, .at = at, .hitByPlayer = people.hitByPlayer(i)});
        // As for the player, a smaller circle lets a person rest a little
        // into a wall, as Box2D allows. Any deeper is inside a solid.
        if (touchesSolid(at, kPedestrianRadius - kSolidOverlapTolerance)) {
            report(i, "is inside a solid");
        }
        // Written as "not within" on purpose: a NaN speed is reported.
        if (!(people.controlSpeed(i) <= kPedestrianRunSpeed + kPedestrianSpeedTolerance)) {
            report(i, "controls ask for more than a run");
        }
        if (people.leftSidewalk(i)) {
            report(i, "left the sidewalk");
        }
        if (people.pastDespawn(i)) {
            report(i, "is past the despawn ring");
        }
        // NaN fails both compares, so broken health is reported too.
        const float health = people.health(i).points;
        const bool alive = health > 0.0F && health <= kMaxHealth;
        if (!alive) {
            report(i, "is dead but still walks");
        }
    }
    // The same rule as for the player: no car may sink into a person. It
    // cannot see a hit that kills: removeDead() took that person away in the
    // same step. Slower hits are still checked.
    checkCarsSinkInto("pedestrian", inWorld, broken);
}

void World::checkCarsSinkInto(std::string_view who, std::span<const PersonOnStreet> people,
                              std::vector<std::string>& broken) const {
    if (people.empty()) {
        return;
    }
    std::vector<Vec2> places;
    places.reserve(people.size());
    for (const PersonOnStreet& person : people) {
        places.push_back(person.at);
    }
    // A city has thousands of cars, so all the people are checked in one pass
    // over them (see Cars::overlapDepths()).
    const std::vector<float> depths = cars_.overlapDepths(places, kPedestrianRadius);
    const std::optional<TurnedBox> playerBox = playerCarBox();
    for (std::size_t k = 0; k < people.size(); ++k) {
        float depth = depths[k];
        // The player's car may have thrown this person into another car.
        // Then only the player's car counts (see kPlayerHitExcuseSteps). The
        // depth is the same as in Cars::overlapDepth(): the signed distance
        // is negative inside the box.
        if (people[k].hitByPlayer) {
            depth =
                playerBox ? kPedestrianRadius - signedDistanceToBox(places[k], *playerBox) : 0.0F;
        }
        // Written as "not within" on purpose: a NaN depth is reported.
        if (!(depth <= kCarOverlapTolerance)) {
            broken.push_back("a car sinks into " + std::string(who) + " " +
                             std::to_string(people[k].slot));
        }
    }
}

void World::checkPlayerOnFoot(std::vector<std::string>& broken) const {
    if (!physics_.enabled(player_)) {
        broken.emplace_back("player is on foot, but its body is turned off");
    }
    // A smaller circle than the player's lets it rest a little into a wall,
    // as Box2D allows. Any deeper means it got inside a solid.
    if (touchesSolid(playerPosition_, kPlayerRadius - kSolidOverlapTolerance)) {
        broken.emplace_back("player is inside a solid");
    }
    // The speed comes from the distance moved in the last step, not from the
    // body's velocity. Box2D pushes a body out of a wall by moving it, and
    // that push does not always stay in the velocity.
    // Another body may push the player faster than a run. The push memory
    // allows that extra speed, but only near a pusher and for a short while.
    if (fasterThanRun(previousPlayerPosition_, playerPosition_, pushMemory_.speed)) {
        broken.emplace_back("player moves faster than a run");
    }
    // The controls on their own must never ask for more than a run. This
    // also catches a too-fast control while a wall keeps the player still.
    // The controls start from the body's real velocity, so after a push they
    // start fast too. That is why they get the same push allowance.
    if (fasterThanRun(playerControlSpeed_, pushMemory_.speed)) {
        broken.emplace_back("player controls ask for more than a run");
    }
}

void World::checkPlayerInCar(std::size_t car, std::vector<std::string>& broken) const {
    // The player's position is the car's, and checkCars() checks the car.
    // So the on-foot checks would only check the car twice, with the wrong
    // size and speed.
    if (car >= cars_.count()) {
        broken.emplace_back("player sits in a car that does not exist");
    }
    if (physics_.enabled(player_)) {
        broken.emplace_back("player is in a car, but its body is still turned on");
    }
}

std::vector<std::string> World::checkInvariants() const {
    std::vector<std::string> broken;
    if (!insideArea(cameraFocus_)) {
        broken.emplace_back("camera focus is outside the area or not finite");
    }
    if (!std::isfinite(cameraDistance_) || cameraDistance_ < kCameraMinDistance ||
        cameraDistance_ > kCameraMaxDistance) {
        broken.emplace_back("camera distance is out of range");
    }
    if (!insideArea(playerPosition_)) {
        broken.emplace_back("player is outside the area or not finite");
    }
    // NaN fails both compares, so a NaN phase is not "in range" either.
    const bool phaseInRange = playerWalk_.phase >= 0.0F && playerWalk_.phase < 1.0F;
    if (!phaseInRange || !std::isfinite(playerWalk_.stride)) {
        broken.emplace_back("player walk cycle is out of range or not finite");
    }
    if (physics_.shapesOn(player_) != 1) {
        broken.emplace_back("player body is missing from the physics world");
    }
    if (playerCar_) {
        checkPlayerInCar(*playerCar_, broken);
    } else {
        checkPlayerOnFoot(broken);
    }
    if (const std::optional<Vec2> crate = cratePosition()) {
        if (!isFinite(*crate) || std::abs(crate->x) > kTestAreaHalfSize ||
            std::abs(crate->y) > kTestAreaHalfSize) {
            broken.emplace_back("crate escaped the test area or is not finite");
        }
    }
    checkCars(broken);
    checkTraffic(broken);
    checkPedestrians(broken);
    checkOfficers(broken);
    checkGun(broken);
    if (const std::optional<std::string_view> problem =
            fallenProblem(fallen_.all(), areaMin_, areaMax_)) {
        broken.emplace_back(*problem);
    }
    checkCash(broken);
    checkPlayerHealth(broken);
    checkCrimes(broken);
    checkWanted(broken);
    // Test scene: every building plus four walls plus the crate.
    // City: one static body holds every solid shape, and one body for each
    // pedestrian and officer slot.
    // Both: one more body for the player, and one for each car. That counts
    // every traffic car, police car, pedestrian and officer too: a body that
    // is off still exists.
    constexpr int kPlayerBodies = 1;
    const int sceneBodies = solids_ ? 1 : static_cast<int>(buildings_.size()) + 4 + 1;
    const int carBodies = static_cast<int>(cars_.count());
    const int peopleBodies =
        static_cast<int>(pedestrianCount() + (officers_ ? officers_->count() : 0));
    const int expectedBodies = sceneBodies + kPlayerBodies + carBodies + peopleBodies;
    if (physics_.bodyCount() != expectedBodies) {
        broken.emplace_back("physics body count does not match the scene");
    }
    // Every body has one shape, except the city's static body. For that one,
    // ask Box2D itself how many shapes it holds: one per polygon triangle,
    // one per circle, plus the edge boxes. That also catches a shape Box2D
    // did not make.
    const int cityShapes =
        solids_ ? colliders_.triangleShapes + colliders_.circleShapes + kCityEdgeBoxes : 0;
    const bool cityShapesOk = !solids_ || physics_.shapesOn(colliders_.body) == cityShapes;
    const int expectedShapes =
        solids_ ? cityShapes + kPlayerBodies + carBodies + peopleBodies : expectedBodies;
    if (!cityShapesOk || physics_.shapeCount() != expectedShapes) {
        broken.emplace_back("physics shape count does not match the scene");
    }
    return broken;
}

} // namespace haganav::core

namespace haganav::core {

namespace {

bool insideBounds(Vec2 p, const CityInfo& city) {
    constexpr float kSlack = 0.5F; // the file rounds points to 0.1 m
    return isFinite(p) && p.x >= city.boundsMin.x - kSlack && p.x <= city.boundsMax.x + kSlack &&
           p.y >= city.boundsMin.y - kSlack && p.y <= city.boundsMax.y + kSlack;
}

} // namespace

std::vector<std::string> checkMapInvariants(const CityMap& map) {
    std::vector<std::string> broken;
    if (map.attribution.empty()) {
        broken.emplace_back("map has no attribution text");
    }
    const auto checkPoints = [&](std::span<const Vec2> points, std::string_view what,
                                 std::size_t index) {
        for (const Vec2 p : points) {
            if (!insideBounds(p, map.city)) {
                broken.push_back(std::string(what) + "[" + std::to_string(index) +
                                 "] has a point outside the bounds");
                return;
            }
        }
    };
    for (std::size_t i = 0; i < map.roads.size(); ++i) {
        checkPoints(map.roads[i].points, "roads", i);
    }
    for (std::size_t i = 0; i < map.buildings.size(); ++i) {
        const MapBuilding& b = map.buildings[i];
        if (!(b.height > 0.0F) || b.footprint.size() < 3) {
            broken.push_back("buildings[" + std::to_string(i) + "] is flat or has < 3 points");
        }
        checkPoints(b.footprint, "buildings", i);
    }
    for (std::size_t i = 0; i < map.landuse.size(); ++i) {
        checkPoints(map.landuse[i].polygon, "landuse", i);
    }
    return broken;
}

} // namespace haganav::core
