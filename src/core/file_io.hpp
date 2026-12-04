#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace haganav::core {

// File paths and whole-file reads that work in any folder.
//
// The problem: Windows has two kinds of file path. A "wide" path holds the
// full Unicode name. A "narrow" (char) path is read in the system's "ANSI
// code page": one old 8-bit encoding, such as Hebrew (1255) or Western
// (1252). A folder name with letters outside that code page cannot be
// written as a narrow path at all. std::filesystem::path::string() makes a
// narrow path, so for such a folder it throws.
//
// raylib opens files with the C function fopen(), which takes a narrow
// path. std::ifstream, on the other hand, takes a std::filesystem::path,
// which keeps the wide name. So we read files ourselves and pass the bytes
// to raylib's "load from memory" functions.

// Reads every byte of a file. Returns nothing if the file cannot be opened
// or read.
[[nodiscard]] std::optional<std::vector<unsigned char>>
readFileBytes(const std::filesystem::path& path);

// Reads a text file. A UTF-8 byte-order mark at the start is dropped.
// Returns nothing if the file cannot be opened or read.
//
// A byte-order mark (BOM) is three bytes, EF BB BF, that some editors put
// at the start of a UTF-8 file. It is invisible in the editor, but a
// parser such as the GLSL shader compiler sees it as a bad character.
[[nodiscard]] std::optional<std::string> readTextFile(const std::filesystem::path& path);

// The path as UTF-8 text, for messages and for raylib's file-type names.
// Unlike path::string(), it never depends on the system code page.
[[nodiscard]] std::string pathToUtf8(const std::filesystem::path& path);

} // namespace haganav::core
