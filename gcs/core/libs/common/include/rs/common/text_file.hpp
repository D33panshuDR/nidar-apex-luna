#pragma once
// Whole-file reads and writes for the configuration the GCS edits (policy.yaml, fleet.yaml, parameter presets).

#include <filesystem>
#include <string>
#include <string_view>

#include "rs/common/error.hpp"

namespace rs {

/// @return the file's content, or kConfig (with the path) if it cannot be read
Result<std::string> read_text_file(const std::filesystem::path& path);

/// @brief Replace a file through a temporary file beside it and a rename, so a crash never leaves half of it.
/// @return kConfig (with the path) on failure; the old file is then untouched
Status write_text_file(const std::filesystem::path& path, std::string_view text);

}  // namespace rs
