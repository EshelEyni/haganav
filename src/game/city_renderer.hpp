#pragma once

#include "core/map/city_map.hpp"

#include <raylib.h>

#include <vector>

namespace haganav::game {

// Draws a loaded city: the ground, land use, roads, and buildings.
//
// The constructor builds every mesh once and uploads it to the GPU. Drawing
// a frame then only sends a few draw calls, not 100,000 triangles' worth of
// work each frame. It needs an open window (a GPU context).
//
// This class owns GPU memory, so it follows RAII: the destructor frees the
// models. Copying is deleted, so the memory can never be freed twice.
class CityRenderer {
public:
    explicit CityRenderer(const core::CityMap& map);
    ~CityRenderer();

    CityRenderer(const CityRenderer&) = delete;
    CityRenderer& operator=(const CityRenderer&) = delete;
    CityRenderer(CityRenderer&&) = delete;
    CityRenderer& operator=(CityRenderer&&) = delete;

    void draw() const;

private:
    std::vector<Model> models_; // drawn in order: land use, roads, buildings
    Vector3 groundCenter_{};
    Vector2 groundSize_{};
};

} // namespace haganav::game
