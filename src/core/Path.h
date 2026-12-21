// UTF-8 <-> filesystem path helpers, so non-ASCII file names work on Windows and macOS.
#pragma once

#include <filesystem>
#include <string>

namespace ac {

std::filesystem::path pathFromUtf8(const std::string& s);
std::string pathToUtf8(const std::filesystem::path& p);

}  // namespace ac
