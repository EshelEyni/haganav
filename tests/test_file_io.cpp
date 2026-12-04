#include "core/file_io.hpp"

#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>
#include <ios>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <vector>

using namespace haganav::core;

namespace {

// A fresh folder in the system temp folder, for one test. The destructor
// deletes it again. It runs even when a CHECK fails, so no files are left.
class TempFolder {
public:
    explicit TempFolder(std::u8string_view name)
        : path_(std::filesystem::temp_directory_path() / std::filesystem::path(name)) {
        std::filesystem::remove_all(path_);
        std::filesystem::create_directories(path_);
    }
    ~TempFolder() {
        std::error_code ec; // a destructor must not throw, so ignore errors here
        std::filesystem::remove_all(path_, ec);
    }
    TempFolder(const TempFolder&) = delete;
    TempFolder& operator=(const TempFolder&) = delete;
    TempFolder(TempFolder&&) = delete;
    TempFolder& operator=(TempFolder&&) = delete;

    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

void writeFile(const std::filesystem::path& path, std::string_view bytes) {
    std::ofstream file(path, std::ios::binary);
    file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}

} // namespace

TEST_CASE("a file under a folder with Hebrew and Cyrillic letters can be read") {
    // The folder name has letters from two scripts. No single Windows code
    // page holds both, so a narrow (char) path could not name this folder.
    // The u8 prefix makes the literal UTF-8, so the path reads it right.
    const TempFolder folder(u8"haganav-read-file-בדיקה-тест");
    const std::filesystem::path file = folder.path() / std::filesystem::path(u8"גופן.ttf");
    // Binary data: a zero byte and bytes above 0x7F must come back unchanged.
    writeFile(file, std::string_view("\x00\x01\x7F\x80\xFF", 5));

    const std::optional<std::vector<unsigned char>> bytes = readFileBytes(file);
    REQUIRE(bytes.has_value());
    CHECK(*bytes == std::vector<unsigned char>{0x00, 0x01, 0x7F, 0x80, 0xFF});
}

TEST_CASE("a missing file gives nothing") {
    const TempFolder folder(u8"haganav-read-file-missing");
    CHECK_FALSE(readFileBytes(folder.path() / "no-such-file.ttf").has_value());
    CHECK_FALSE(readTextFile(folder.path() / "no-such-file.fs").has_value());
    // A folder is not a file.
    CHECK_FALSE(readFileBytes(folder.path()).has_value());
}

TEST_CASE("an empty file reads as empty, not as missing") {
    const TempFolder folder(u8"haganav-read-file-empty");
    const std::filesystem::path file = folder.path() / "empty.txt";
    writeFile(file, "");
    const std::optional<std::vector<unsigned char>> bytes = readFileBytes(file);
    REQUIRE(bytes.has_value());
    CHECK(bytes->empty());
}

TEST_CASE("a text file loses its byte-order mark, a byte file keeps it") {
    const TempFolder folder(u8"haganav-read-file-bom-עברית");
    const std::filesystem::path file = folder.path() / "shader.fs";
    writeFile(file, "\xEF\xBB\xBF#version 330\r\n");

    // Text: the mark is gone. Line endings stay as they are on disk.
    CHECK(readTextFile(file) == std::optional<std::string>("#version 330\r\n"));

    // Bytes: every byte is kept, the mark included.
    const std::optional<std::vector<unsigned char>> bytes = readFileBytes(file);
    REQUIRE(bytes.has_value());
    REQUIRE(bytes->size() == 17);
    CHECK((*bytes)[0] == 0xEF);
}

TEST_CASE("a text file without a byte-order mark is unchanged") {
    const TempFolder folder(u8"haganav-read-file-plain");
    const std::filesystem::path file = folder.path() / "plain.txt";
    // Only a mark at the very start is dropped. One later in the text stays.
    writeFile(file, "a\xEF\xBB\xBF");
    CHECK(readTextFile(file) == std::optional<std::string>("a\xEF\xBB\xBF"));
}

TEST_CASE("a path turns into UTF-8 text, whatever the code page") {
    // Hebrew and Cyrillic in one name: path::string() would throw here.
    const std::filesystem::path path(u8"C:/Users/בדיקה-тест/map.json");
    CHECK(pathToUtf8(path) == "C:/Users/בדיקה-тест/map.json");
    CHECK(pathToUtf8(path.extension()) == ".json");
    CHECK(pathToUtf8(std::filesystem::path()).empty());
}

// CMake passes the repo folder to the code as a u8"..." literal (see
// tests/CMakeLists.txt). On Windows, std::filesystem::path reads a plain
// "..." literal in the system code page, so a folder name with Hebrew
// letters would come out garbled. CI builds in an ASCII folder, so no test
// would notice if the u8 went missing. This check fails the build instead.
static_assert(std::is_same_v<std::remove_cvref_t<decltype(HAGANAV_TEST_DATA_DIR[0])>, char8_t>,
              "HAGANAV_TEST_DATA_DIR must be a u8 literal (see tests/CMakeLists.txt)");
