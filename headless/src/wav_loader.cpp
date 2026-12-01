#include "wav_loader.h"

#include <cstring>
#include <fstream>

namespace {
    uint32_t le32(const unsigned char *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
    uint16_t le16(const unsigned char *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
}

bool loadWavMono16(const std::string &path, std::vector<int16_t> *out, std::string *error) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { *error = "cannot open " + path; return false; }

    std::vector<unsigned char> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (d.size() < 12 || std::memcmp(d.data(), "RIFF", 4) != 0 || std::memcmp(d.data() + 8, "WAVE", 4) != 0) {
        *error = "not a RIFF/WAVE file: " + path;
        return false;
    }

    int channels = 0, bits = 0, format = 0;
    size_t pos = 12;
    while (pos + 8 <= d.size()) {
        const uint32_t size = le32(&d[pos + 4]);
        const unsigned char *body = &d[pos + 8];
        const size_t avail = std::min<size_t>(size, d.size() - pos - 8);

        if (std::memcmp(&d[pos], "fmt ", 4) == 0 && avail >= 16) {
            format = le16(body);
            channels = le16(body + 2);
            bits = le16(body + 14);
        }
        else if (std::memcmp(&d[pos], "data", 4) == 0) {
            if ((format != 1 && format != 0xFFFE) || bits != 16 || channels < 1) {
                *error = "unsupported WAV format (need 16-bit PCM): " + path;
                return false;
            }
            const size_t frames = avail / (2 * channels);
            out->resize(frames);
            for (size_t i = 0; i < frames; ++i) {
                (*out)[i] = (int16_t)le16(body + i * 2 * channels);
            }
            return true;
        }

        pos += 8 + size + (size & 1);
    }

    *error = "no data chunk in " + path;
    return false;
}
