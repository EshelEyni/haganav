#include "core/file_io.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <ios>
#include <ranges>
#include <string_view>
#include <system_error>

namespace haganav::core {

namespace {

// Reads the whole file into a container of bytes: a std::string or a
// std::vector<unsigned char>. Returns nothing if the file cannot be opened
// or read.
//
// This is a function template. `Bytes` stands for the container type, and
// the compiler writes one version of this function for each type we use.
// So each caller gets its bytes straight in the container it wants, with no
// second full copy of the file.
template <typename Bytes>
std::optional<Bytes> readAll(const std::filesystem::path& path) {
    // Windows refuses to open a folder as a file. macOS and Linux open it,
    // and only the reading fails. So check for a folder first. With an
    // error_code, is_directory() reports trouble there and does not throw.
    std::error_code error;
    if (std::filesystem::is_directory(path, error)) {
        return std::nullopt;
    }
    // Binary mode: read the bytes exactly as they are on disk. Text mode on
    // Windows would turn "\r\n" into "\n".
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        return std::nullopt;
    }
    // Jump to the end to learn the size, then back to the start. With the
    // room reserved up front, the container never has to grow and move.
    file.seekg(0, std::ios::end);
    const std::streamoff size = file.tellg();
    file.seekg(0, std::ios::beg);
    if (!file || size < 0) {
        return std::nullopt;
    }
    Bytes bytes;
    bytes.reserve(static_cast<std::size_t>(size));

    // At the end of the file, read() sets eof and fail, which is normal.
    // Only bad() means a real read error.
    std::array<char, 4096> chunk{};
    while (file.read(chunk.data(), static_cast<std::streamsize>(chunk.size())) ||
           file.gcount() > 0) {
        const std::string_view piece(chunk.data(), static_cast<std::size_t>(file.gcount()));
        for (const char c : piece) {
            // range_value_t<Bytes> is the container's element type: char or
            // unsigned char. char may be signed, so cast on purpose.
            bytes.push_back(static_cast<std::ranges::range_value_t<Bytes>>(c));
        }
    }
    if (file.bad()) {
        return std::nullopt;
    }
    return bytes;
}

} // namespace

std::optional<std::vector<unsigned char>> readFileBytes(const std::filesystem::path& path) {
    return readAll<std::vector<unsigned char>>(path);
}

std::optional<std::string> readTextFile(const std::filesystem::path& path) {
    std::optional<std::string> text = readAll<std::string>(path);
    if (!text) {
        return std::nullopt;
    }
    constexpr std::string_view kUtf8Bom = "\xEF\xBB\xBF";
    if (text->starts_with(kUtf8Bom)) {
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
