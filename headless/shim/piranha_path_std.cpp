// Drop-in replacement for piranha/src/path.cpp that uses std::filesystem
// instead of Boost.Filesystem, so the scripting compiler can be built on
// systems without Boost development headers (e.g. a stock Raspberry Pi OS).

#include <filesystem>
#include <system_error>

// piranha/include/path.h forward-declares `class boost::filesystem::path`.
// Satisfy that declaration with a thin subclass of std::filesystem::path.
namespace boost {
    namespace filesystem {
        class path : public std::filesystem::path {
        public:
            using std::filesystem::path::path;
            path() = default;
            path(const std::filesystem::path &p) : std::filesystem::path(p) {}
        };
    } /* namespace filesystem */
} /* namespace boost */

#include <piranha/include/path.h>
#include <piranha/include/memory_tracker.h>

using bpath = boost::filesystem::path;

piranha::Path::Path(const std::string &path) {
    m_path = nullptr;
    setPath(path);
}

piranha::Path::Path(const char *path) {
    m_path = nullptr;
    setPath(std::string(path));
}

piranha::Path::Path(const Path &path) {
    m_path = TRACK(new bpath);
    *m_path = path.getBoostPath();
}

piranha::Path::Path() {
    m_path = nullptr;
}

piranha::Path::Path(const bpath &path) {
    m_path = TRACK(new bpath);
    *m_path = path;
}

piranha::Path::~Path() {
    if (m_path != nullptr) delete FTRACK(m_path);
}

std::string piranha::Path::toString() const {
    return m_path->string();
}

void piranha::Path::setPath(const std::string &path) {
    if (m_path != nullptr) delete FTRACK(m_path);

    m_path = TRACK(new bpath(path));
}

bool piranha::Path::operator==(const Path &path) const {
    std::error_code ec;
    const bool eq = std::filesystem::equivalent(getBoostPath(), path.getBoostPath(), ec);
    if (ec) {
        return getBoostPath().lexically_normal() == path.getBoostPath().lexically_normal();
    }

    return eq;
}

piranha::Path piranha::Path::append(const Path &path) const {
    return Path(bpath(getBoostPath() / path.getBoostPath()));
}

void piranha::Path::getParentPath(Path *path) const {
    path->m_path = TRACK(new bpath);
    *path->m_path = m_path->parent_path();
}

const piranha::Path &piranha::Path::operator=(const Path &b) {
    if (m_path != nullptr) delete FTRACK(m_path);

    m_path = TRACK(new bpath);
    *m_path = b.getBoostPath();

    return *this;
}

std::string piranha::Path::getExtension() const {
    return m_path->extension().string();
}

std::string piranha::Path::getStem() const {
    return m_path->stem().string();
}

bool piranha::Path::isAbsolute() const {
    return m_path->is_absolute();
}

bool piranha::Path::exists() const {
    std::error_code ec;
    return std::filesystem::exists(*m_path, ec);
}
