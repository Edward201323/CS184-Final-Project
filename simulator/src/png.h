// Minimal PNG writer, for screenshots.
#pragma once

#include <string>
#include <vector>

// `rgb` holds width * height * 3 bytes, top row first. The file is written
// uncompressed, so it is large. Returns false if it cannot be written.
bool writePng(const std::string& path, int width, int height, const std::vector<unsigned char>& rgb);
