#pragma once

#include <filesystem>
#include <optional>
#include <system_error>
#include <type_traits>

namespace haganav::game {

// The folder must be a u8"..." (UTF-8) literal. A plain literal would be read
// in the system code page and garble a non-ASCII folder (see src/CMakeLists.txt).
static_assert(std::is_same_v<std::remove_cvref_t<decltype(HAGANAV_ASSETS_DIR[0])>, char8_t>,
              "HAGANAV_ASSETS_DIR must be a u8 literal (see src/CMakeLists.txt)");

// Finds a file in the assets folder, such as "fonts/DejaVuSans.ttf".
// It looks first under ./assets, so a game folder with its own assets
// works. Then it looks in the repo's assets folder, which CMake passes in
// as HAGANAV_ASSETS_DIR. Returns nothing if neither has the file.
[[nodiscard]] inline std::optional<std::filesystem::path>
findAsset(const std::filesystem::path& relativePath) {
    std::error_code ec; // the non-throwing overload of exists() reports errors here
    for (const std::filesystem::path& dir :
         {std::filesystem::path("assets"), std::filesystem::path(HAGANAV_ASSETS_DIR)}) {
        std::filesystem::path file = dir / relativePath;
        // Callers write "/" between folders. make_preferred() turns every
        // separator into the system's own ("\" on Windows), so paths in the
        // log look the same everywhere.
        file.make_preferred();
        if (std::filesystem::exists(file, ec)) {
            return file;
        }
    }
    return std::nullopt;
}

} // namespace haganav::game
