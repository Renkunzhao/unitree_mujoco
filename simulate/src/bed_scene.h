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

// A bed is a pure world XML file kept outside this repository. It is inserted into
// scene_trampoline.xml in memory; this repository only ships the public 3x3 disc.
struct Go2BedSpec
{
    std::filesystem::path robot_scene;
    std::filesystem::path bed_xml;
    std::string robot_xml;
};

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

// `ground` is the flat scene, `ground_001` the flat scene with go2_trampoline.xml. Anything else
// must be an existing .xml file; relative paths start at `base_dir`.
inline Go2BedSpec ResolveGo2Bed(
    const std::string& bed, const std::filesystem::path& base_dir = std::filesystem::current_path())
{
    if (bed == "ground")
    {
        return {"scene.xml", {}, {}};
    }
    if (bed == "ground_001")
    {
        return {"scene.xml", {}, "go2_trampoline.xml"};
    }
    const std::filesystem::path path = base_dir / bed;
    if (path.extension() != ".xml")
    {
        throw std::runtime_error(
            "Unknown --bed '" + bed + "'; expected a bed .xml path, ground or ground_001");
    }
    if (!std::filesystem::is_regular_file(path))
    {
        throw std::runtime_error("--bed file not found: " + path.string());
    }
    return {"scene_trampoline.xml", std::filesystem::canonical(path), "go2_trampoline.xml"};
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

inline std::string BuildGo2TrampolineSceneXml(
    const std::filesystem::path& scene_path, const Go2BedSpec& spec)
{
    const std::string context = scene_path.string();
    std::string xml = ReplaceExactOnce(
        ReadFile(scene_path),
        "<include file=\"go2_trampoline.xml\"/>",
        "<include file=\"" + spec.robot_xml + "\"/>",
        context);
    return ReplaceExactOnce(
        xml,
        "<include file=\"beds/disc3_3x3.xml\"/>",
        "<include file=\"" + spec.bed_xml.generic_string() + "\"/>",
        context);
}

inline std::string BuildGo2GroundSceneXml(
    const std::filesystem::path& scene_path, const std::string& robot_xml)
{
    return ReplaceExactOnce(
        ReadFile(scene_path),
        "<include file=\"go2.xml\"/>",
        "<include file=\"" + robot_xml + "\"/>",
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
