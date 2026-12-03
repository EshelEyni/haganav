#pragma once

#include "core/map/city_map.hpp"
#include "game/shadow_mask.hpp"

#include <raylib.h>

#include <vector>

namespace haganav::game {

// Draws a loaded city: the ground, land use, roads, sun shadows, and
// buildings.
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

    // Draws the city seen from `camera`, with the sun shadows on the ground.
    // Call it between BeginDrawing() and EndDrawing(), outside BeginMode3D:
    // it runs its own 3D passes, with the shadow mask between them.
    void draw(const Camera3D& camera);

private:
    // The GPU models, in layers. A layer with no triangles has no model.
    std::vector<Model> ground_;    // land use, then roads
    std::vector<Model> buildings_; // walls and roofs
    std::vector<Model> shadows_;   // shadow shapes, drawn only into the mask
    ShadowMask shadowMask_;
    Vector3 groundCenter_{};
    Vector2 groundSize_{};
};

} // namespace haganav::game
