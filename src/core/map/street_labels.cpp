#include "core/map/street_labels.hpp"

#include "core/text/bidi.hpp"
#include "core/text/label_font.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <string_view>

namespace haganav::core {

namespace {

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// A label we may keep, before the spacing filter.
struct Candidate {
    std::size_t roadIndex = 0;
    float length = 0.0F;
    Vec2 position;
};

} // namespace

float polylineLength(std::span<const Vec2> points) {
    float total = 0.0F;
    for (std::size_t i = 1; i < points.size(); ++i) {
        total += distanceBetween(points[i - 1], points[i]);
    }
    return total;
}

Vec2 pointAlong(std::span<const Vec2> points, float distance) {
    if (points.empty()) {
        return Vec2{};
    }
    float left = std::max(distance, 0.0F);
    for (std::size_t i = 1; i < points.size(); ++i) {
        const Vec2 a = points[i - 1];
        const Vec2 b = points[i];
        const float segment = distanceBetween(a, b);
        if (left <= segment && segment > 0.0F) {
            const float t = left / segment;
            return Vec2{lerp(a.x, b.x, t), lerp(a.y, b.y, t)};
        }
        left -= segment;
    }
    return points.back();
}

std::vector<StreetLabel> buildStreetLabels(const CityMap& map, float spacing) {
    std::vector<Candidate> candidates;
    for (std::size_t i = 0; i < map.roads.size(); ++i) {
        const Road& road = map.roads[i];
        // A name the label font cannot draw, such as one in Arabic, would
        // show as a row of "?". That street gets no label.
        if (road.nameHe.empty() || !labelFontCanDraw(toVisualOrder(road.nameHe))) {
            continue;
        }
        const float length = polylineLength(road.points);
        if (length < kStreetLabelMinRoadLength) {
            continue;
        }
        candidates.push_back(Candidate{i, length, pointAlong(road.points, length / 2.0F)});
    }

    // Longest first. stable_sort keeps file order for equal lengths, so the
    // result does not depend on how the sort breaks ties.
    std::ranges::stable_sort(
        candidates, [](const Candidate& a, const Candidate& b) { return a.length > b.length; });

    // The labels already kept for each name. The map key is a view into the
    // road's name; the CityMap outlives this function, so the view stays valid.
    std::map<std::string_view, std::vector<Vec2>> keptByName;
    std::vector<StreetLabel> labels;
    for (const Candidate& c : candidates) {
        const Road& road = map.roads[c.roadIndex];
        std::vector<Vec2>& kept = keptByName[road.nameHe];
        const bool tooClose = std::ranges::any_of(
            kept, [&](Vec2 other) { return distanceBetween(other, c.position) < spacing; });
        if (tooClose) {
            continue;
        }
        kept.push_back(c.position);
        labels.push_back(StreetLabel{c.position, toVisualOrder(road.nameHe), c.length});
    }
    return labels;
}

} // namespace haganav::core
