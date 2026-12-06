#include "png.h"

#include <algorithm>
#include <cstdint>
#include <fstream>

namespace {

void appendBigEndian(std::string& out, uint32_t value) {
    for (int shift = 24; shift >= 0; shift -= 8) out.push_back(static_cast<char>(value >> shift));
}

uint32_t crc32(const std::string& bytes) {
    uint32_t crc = 0xFFFFFFFFu;
    for (unsigned char byte : bytes) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1)));
    }
    return ~crc;
}

// A PNG chunk: length, four-letter type, data, then a checksum of type and data.
void appendChunk(std::string& out, const char* type, const std::string& data) {
    appendBigEndian(out, static_cast<uint32_t>(data.size()));
    std::string body = std::string(type, 4) + data;
    out += body;
    appendBigEndian(out, crc32(body));
}

}  // namespace

bool writePng(const std::string& path, int width, int height, const std::vector<unsigned char>& rgb) {
    // Every row starts with a filter byte; 0 means the pixels follow as they are.
    std::string rows;
    rows.reserve(static_cast<size_t>(height) * (width * 3 + 1));
    for (int y = 0; y < height; ++y) {
        rows.push_back(0);
        rows.append(reinterpret_cast<const char*>(&rgb[static_cast<size_t>(y) * width * 3]), width * 3);
    }

    // PNG wants the rows as a zlib stream. "Stored" blocks hold the bytes
    // uncompressed, at most 65535 per block, followed by an Adler-32 checksum.
    std::string zlib = "\x78\x01";
    uint32_t a = 1, b = 0;
    for (size_t start = 0; start < rows.size(); start += 65535) {
        size_t size = std::min<size_t>(65535, rows.size() - start);
        zlib.push_back(start + size == rows.size() ? 1 : 0);  // 1 marks the last block
        zlib.push_back(static_cast<char>(size & 0xFF));
        zlib.push_back(static_cast<char>(size >> 8));
        zlib.push_back(static_cast<char>(~size & 0xFF));
        zlib.push_back(static_cast<char>((~size >> 8) & 0xFF));
        zlib.append(rows, start, size);
        for (size_t i = start; i < start + size; ++i) {
            a = (a + static_cast<unsigned char>(rows[i])) % 65521;
            b = (b + a) % 65521;
        }
    }
    appendBigEndian(zlib, (b << 16) | a);

    std::string header;
    appendBigEndian(header, static_cast<uint32_t>(width));
    appendBigEndian(header, static_cast<uint32_t>(height));
    header += std::string("\x08\x02\x00\x00\x00", 5);  // 8 bits per channel, RGB, no interlacing

    std::string png = "\x89PNG\r\n\x1a\n";
    appendChunk(png, "IHDR", header);
    appendChunk(png, "IDAT", zlib);
    appendChunk(png, "IEND", "");

    std::ofstream file(path, std::ios::binary);
    file.write(png.data(), static_cast<std::streamsize>(png.size()));
    return static_cast<bool>(file);
}
