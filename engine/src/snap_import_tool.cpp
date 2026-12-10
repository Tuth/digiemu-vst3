// snap_import <in.snap> <out.native> - the C++ twin of tools/snap_export2.py.
#include <chrono>
#include <cstdio>

#include "snap_import.h"

int main(int argc, char** argv) {
    if (argc != 3) {
        fprintf(stderr, "usage: snap_import <in.snap> <out.native>\n");
        return 2;
    }
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<uint8_t> out;
    std::string err;
    if (!cf::importSnapshotFile(argv[1], out, &err)) {
        fprintf(stderr, "snap_import: %s\n", err.c_str());
        return 1;
    }
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    FILE* f = fopen(argv[2], "wb");
    if (!f || fwrite(out.data(), 1, out.size(), f) != out.size()) {
        fprintf(stderr, "snap_import: cannot write %s\n", argv[2]);
        return 1;
    }
    fclose(f);
    printf("snap_import: %zu bytes in %.1f ms\n", out.size(), ms);
    return 0;
}
