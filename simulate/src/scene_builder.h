#pragma once

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>

#include <boost/uuid/detail/sha1.hpp>
#include <mujoco/mujoco.h>

namespace param
{

// Scenes hold only the environment and robots only the robot; they are joined in memory, so no
// file is needed per robot-scene pair. A bed is a trampoline kept outside this repository.
// scenes/compose.py follows the same rules.
inline constexpr const char* kBedScene = "trampoline";
inline constexpr const char* kBedMarker = "<!-- BED: replaced by the --bed file -->";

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

// The scene with the robot first and the bed, if any, at its marker. Relative files become absolute.
inline std::string BuildSceneXml(
    const std::filesystem::path& robot_xml,
    const std::filesystem::path& scene_xml,
    const std::filesystem::path& bed_xml = {})
{
    const auto body_start = [](const std::string& xml, const std::filesystem::path& path) {
        const std::size_t tag = xml.find("<mujoco");
        const std::size_t end = tag == std::string::npos ? tag : xml.find('>', tag);
        if (end == std::string::npos)
        {
            throw std::runtime_error("No <mujoco> element in " + path.string());
        }
        return end + 1;
    };
    const auto absolute_files = [](const std::string& xml, const char* pattern,
                                   const std::filesystem::path& file) {
        const std::string folder = std::filesystem::absolute(file).parent_path().string();
        return std::regex_replace(xml, std::regex(pattern), "$1" + folder + "/$2");
    };

    std::string robot =
        absolute_files(ReadFile(robot_xml), R"re((\bmeshdir=")([^/"][^"]*"))re", robot_xml);
    const std::size_t start = body_start(robot, robot_xml);
    robot = robot.substr(start, robot.rfind("</mujoco>") - start);

    std::string scene = absolute_files(
        ReadFile(scene_xml), R"re((<(?:include|hfield)\b[^>]*\bfile=")([^/"][^"]*"))re", scene_xml);
    const std::size_t marker = scene.find(kBedMarker);
    if ((marker == std::string::npos) != bed_xml.empty())
    {
        throw std::runtime_error(
            scene_xml.string() + (bed_xml.empty() ? " needs --bed" : " has no place for --bed"));
    }
    if (!bed_xml.empty())
    {
        scene.replace(
            marker, std::string(kBedMarker).size(),
            "<include file=\"" + std::filesystem::absolute(bed_xml).string() + "\"/>");
    }
    return scene.insert(body_start(scene, scene_xml), robot);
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
