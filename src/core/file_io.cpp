#include "core/file_io.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <fstream>
#include <ios>
#include <string_view>

namespace haganav::core {

namespace {

// Reads the whole file into a string. A std::string can hold any bytes,
// zeros included, so it works for binary files too.
std::optional<std::string> readAll(const std::filesystem::path& path) {
    // Binary mode: read the bytes exactly as they are on disk. Text mode on
    // Windows would turn "\r\n" into "\n".
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        return std::nullopt;
    }
    // Read in chunks. At the end of the file, read() sets eof and fail,
    // which is normal. Only bad() means a real read error.
    std::string bytes;
    std::array<char, 4096> chunk{};
    while (file.read(chunk.data(), static_cast<std::streamsize>(chunk.size())) ||
           file.gcount() > 0) {
        bytes.append(chunk.data(), static_cast<std::size_t>(file.gcount()));
    }
    if (file.bad()) {
        return std::nullopt;
    }
    return bytes;
}

} // namespace

std::optional<std::vector<unsigned char>> readFileBytes(const std::filesystem::path& path) {
    const std::optional<std::string> text = readAll(path);
    if (!text) {
        return std::nullopt;
    }
    // char may be signed, so each byte is converted on its own, on purpose.
    std::vector<unsigned char> bytes(text->size());
    std::ranges::transform(*text, bytes.begin(),
                           [](char c) { return static_cast<unsigned char>(c); });
    return bytes;
}

std::optional<std::string> readTextFile(const std::filesystem::path& path) {
    std::optional<std::string> text = readAll(path);
    constexpr std::string_view kUtf8Bom = "\xEF\xBB\xBF";
    if (text && text->starts_with(kUtf8Bom)) {
        text->erase(0, kUtf8Bom.size());
    }
    return text;
}

std::string pathToUtf8(const std::filesystem::path& path) {
    // u8string() holds char8_t, C++20's type for UTF-8 bytes. Most of our
    // code uses std::string for UTF-8, so copy the bytes over one by one.
    const std::u8string utf8 = path.u8string();
    std::string text(utf8.size(), '\0');
    std::ranges::transform(utf8, text.begin(), [](char8_t c) { return static_cast<char>(c); });
    return text;
}

} // namespace haganav::core
