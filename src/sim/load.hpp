#pragma once
#include <cstdio>

#include "../core/dbc.hpp"

namespace bm {

// Start-up only: read a DBC file into a fixed buffer and parse it.
inline bool loadDbc(const char* path, Dbc& dbc) {
    static char text[16384];
    std::FILE* file = std::fopen(path, "rb");
    if (!file) {
        std::fprintf(stderr, "cannot open %s\n", path);
        return false;
    }
    const std::size_t n = std::fread(text, 1, sizeof text - 1, file);
    const bool whole = std::feof(file) != 0;
    std::fclose(file);
    text[n] = '\0';
    const int badLine = whole ? dbc.parse(text) : -1;
    if (badLine != 0) std::fprintf(stderr, "%s: bad or too long (line %d)\n", path, badLine);
    return badLine == 0;
}

}  // namespace bm
