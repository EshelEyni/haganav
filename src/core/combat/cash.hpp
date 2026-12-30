#pragma once

// The rules for money (#340): what a dead person drops, how the player picks
// it up, what the gun costs, and what the clinic and the police take. This is
// pure logic with no Box2D and no raylib.
//
// Money is a whole number of shekels, never a float. A float rounds, so sums
// of floats would slowly stop adding up.

#include "core/art/mulberry32.hpp"
#include "core/fixed_timestep.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <span>
#include <string>
#include <vector>

namespace haganav::core {

// --- Prices ---------------------------------------------------------------------

// The start cash buys the gun and two more packs, and leaves 20 shekels.
inline constexpr int kStartCash = 200;
inline constexpr int kGunPrice = 100; // the gun, with one pack of 60 shots
inline constexpr int kAmmoPrice = 40; // one more pack of 60 shots

// A dead person drops kMinDrop to kMaxDrop shekels, in steps of kDropStep.
// A player with nothing needs at most ten dead people to buy the gun.
inline constexpr int kMinDrop = 10;
inline constexpr int kMaxDrop = 40;
inline constexpr int kDropStep = 5;

// What one dead person drops. Every amount is equally likely, so the average
// is 25. It draws exactly one number. The caller owns the random numbers.
[[nodiscard]] int dropAmount(Mulberry32& random);

// What the clinic takes from a player who has `cash`: 20%, rounded up. It is
// never more than `cash`. Without cash (or with less than none) it is 0.
[[nodiscard]] int clinicFee(int cash);

// The fine takes this many percent of the cash for each wanted level. So at
// level 5 it takes as much as the clinic, and never more.
inline constexpr int kFinePercentPerLevel = 4;

// What the police take from a player whom they arrest at this wanted level,
// rounded up. It is never more than `cash`. Without cash (or with less than
// none), or at level 0, it is 0.
[[nodiscard]] int arrestFine(int cash, int level);

// --- The wallet -----------------------------------------------------------------

// The player's cash, and where it came from and went to. The totals only
// grow. So the headless checks can add everything up and find lost money.
// Change a wallet only with the functions below.
struct Wallet {
    int startCash = kStartCash;
    int cash = startCash; // in hand now, never below 0
    int pickedUp = 0;
    int spent = 0;
    int paidAtClinic = 0;
    int paidInFines = 0;
};

// Adds money from the street. A negative amount adds nothing.
void pickUp(Wallet& wallet, int amount);

// Pays `price` and returns true. If the player cannot pay it, or the price is
// negative, it changes nothing and returns false.
[[nodiscard]] bool spend(Wallet& wallet, int price);

// Pays the clinic's fee, and returns how much that was.
int payClinic(Wallet& wallet);

// The same for the fine of an arrest.
int payFine(Wallet& wallet, int level);

// True if the cash in hand is what the totals say, and is not below 0.
[[nodiscard]] bool addsUp(const Wallet& wallet);

// --- Cash on the ground -----------------------------------------------------------

inline constexpr std::size_t kMaxCashDrops = 30;
inline constexpr int kCashDropSteps = 60 * kSimHz; // a drop lies for 60 s

struct CashDrop {
    Vec2 position;
    int amount = 0;                 // shekels
    int stepsLeft = kCashDropSteps; // simulation steps until it is gone
};

// The player on foot takes every drop whose center is this close to their own
// center. No key is needed.
inline constexpr float kCashReach = 1.0F; // meters

// All the cash that lies on the ground.
class CashDrops {
public:
    CashDrops();

    // Puts cash on the ground. When there are kMaxCashDrops already, the
    // oldest one goes. An amount of 0 or less adds nothing.
    void add(Vec2 position, int amount);

    // Runs one simulation step. Drops that lay for kCashDropSteps steps go.
    void step();

    // Takes every drop at most `radius` meters from `position` off the ground.
    // Returns the sum, or 0 if there was none.
    [[nodiscard]] int takeNear(Vec2 position, float radius);

    // Oldest first. Any change to the drops makes this view invalid.
    [[nodiscard]] std::span<const CashDrop> all() const { return drops_; }

private:
    std::vector<CashDrop> drops_;
};

// --- Text -----------------------------------------------------------------------

// The amount as the HUD shows it, in UTF-8: "₪ 12,480".
[[nodiscard]] std::string formatCash(int amount);

// The amount for use inside a Hebrew sentence, in logical order: "12,480 ₪".
// After toVisualOrder() the sign stands to the left of the number, with a
// space between them. So on screen it looks just like formatCash().
// Do not put formatCash() into a Hebrew sentence. The space cuts the sign off
// from its number, and the sign would end up on the right.
[[nodiscard]] std::string formatPriceInHebrew(int amount);

} // namespace haganav::core
