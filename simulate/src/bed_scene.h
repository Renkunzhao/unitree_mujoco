#pragma once

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

#include <boost/uuid/detail/sha1.hpp>
#include <mujoco/mujoco.h>

namespace param
{

// A bed is a pure world XML file kept outside this repository and shared by all robots. It is
// inserted into the robot's scene_trampoline.xml in memory.
inline constexpr const char* kBedScene = "scene_trampoline.xml";
inline constexpr const char* kBedMarker = "<!-- BED: replaced by the --bed file -->";

inline std::string ReplaceExactOnce(
    const std::string& haystack,
    const std::string& needle,
    const std::string& replacement,
    const std::string& context_label)
{
    const std::size_t pos = haystack.find(needle);
    if (pos == std::string::npos)
    {
        throw std::runtime_error(
            "Expected '" + needle + "' in " + context_label);
    }
    std::string out = haystack;
    out.replace(pos, needle.size(), replacement);
    return out;
}

// The bed file, or an empty path for `ground`. Relative paths start at `base_dir`.
inline std::filesystem::path ResolveBed(
    const std::string& bed, const std::filesystem::path& base_dir = std::filesystem::current_path())
{
    if (bed == "ground")
    {
        return {};
    }
    const std::filesystem::path path = base_dir / bed;
    if (path.extension() != ".xml")
    {
        throw std::runtime_error(
            "Unknown --bed '" + bed + "'; expected a bed .xml path or ground");
    }
    if (!std::filesystem::is_regular_file(path))
    {
        throw std::runtime_error("--bed file not found: " + path.string());
    }
    return std::filesystem::canonical(path);
}

inline std::string ReadFile(const std::filesystem::path& path)
{
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs)
    {
        throw std::runtime_error("Failed to open " + path.string());
    }
    std::ostringstream buffer;
    buffer << ifs.rdbuf();
    return buffer.str();
}

// Same digest as `sha1sum`, logged so a run can be traced to the exact bed file.
inline std::string FileSha1(const std::filesystem::path& path)
{
    const std::string content = ReadFile(path);
    boost::uuids::detail::sha1 sha1;
    sha1.process_bytes(content.data(), content.size());
    unsigned int digest[5];
    sha1.get_digest(digest);
    std::ostringstream out;
    for (const unsigned int word : digest)
    {
        out << std::hex << std::setw(8) << std::setfill('0') << word;
    }
    return out.str();
}

inline std::string BuildBedSceneXml(
    const std::filesystem::path& scene_path, const std::filesystem::path& bed_xml)
{
    return ReplaceExactOnce(
        ReadFile(scene_path),
        kBedMarker,
        "<include file=\"" + bed_xml.generic_string() + "\"/>",
        scene_path.string());
}

class ScopedMjVfs
{
public:
    ScopedMjVfs()
    {
        mj_defaultVFS(&vfs_);
    }

    ~ScopedMjVfs()
    {
        mj_deleteVFS(&vfs_);
    }

    ScopedMjVfs(const ScopedMjVfs&) = delete;
    ScopedMjVfs& operator=(const ScopedMjVfs&) = delete;

    void AddBuffer(const std::string& virtual_path, const std::string& content)
    {
        const int rc = mj_addBufferVFS(
            &vfs_, virtual_path.c_str(), content.data(), static_cast<int>(content.size()));
        if (rc != 0)
        {
            throw std::runtime_error(
                "mj_addBufferVFS failed for '" + virtual_path + "' (rc=" +
                std::to_string(rc) + ")");
        }
    }

    const mjVFS* get() const
    {
        return &vfs_;
    }

private:
    mjVFS vfs_{};
};

}  // namespace param
