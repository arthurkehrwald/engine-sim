#ifndef ENGINE_SIM_HEADLESS_WAV_LOADER_H
#define ENGINE_SIM_HEADLESS_WAV_LOADER_H

#include <cstdint>
#include <string>
#include <vector>

// Minimal RIFF/WAVE reader for 16-bit PCM files. Multi-channel files are
// reduced to their first channel.
bool loadWavMono16(const std::string &path, std::vector<int16_t> *out, std::string *error);

#endif /* ENGINE_SIM_HEADLESS_WAV_LOADER_H */
