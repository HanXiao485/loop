#include "version_generator/version_generator.hpp"

VersionGenerator::VersionGenerator()
{
    // Constructor can be empty or initialize something if needed
}

std::string VersionGenerator::getSoftwareVersion()
{
    return SOFTWARE_VERSION;
}
std::string VersionGenerator::getSoftwareBranch()
{
    std::string branchName = executeCommand("git rev-parse --abbrev-ref HEAD");

    // Remove newline characters
    branchName.erase(std::remove(branchName.begin(), branchName.end(), '\n'), branchName.end());

    std::stringstream version;
    version << branchName;

    return version.str();
}

std::string VersionGenerator::getSoftwareTag()
{
    std::string tagName = executeCommand("git describe");

    // Remove newline characters
    tagName.erase(std::remove(tagName.begin(), tagName.end(), '\n'), tagName.end());

    std::stringstream version;
    version << tagName;

    return version.str();
}

std::string VersionGenerator::getSoftwarecommit()
{
    std::string commitHash = executeCommand("git rev-parse --short HEAD");

    // Remove newline characters
    commitHash.erase(std::remove(commitHash.begin(), commitHash.end(), '\n'), commitHash.end());

    std::stringstream version;
    version << commitHash;
    return version.str();
}
std::string VersionGenerator::getSoftwareDate()
{
    // 获取最新的提交时间
    std::string commitDate = executeCommand("git log -1 --format=%cd");

    commitDate.erase(std::remove(commitDate.begin(), commitDate.end(), '\n'), commitDate.end());
    std::string formattedCommitDate = formatCommitDate(commitDate);

    std::stringstream info;
    info << formattedCommitDate;
    return info.str();
}

std::string VersionGenerator::getSoftwareAuthor()
{
    // 获取最新的提交人
    std::string commitAuthor = executeCommand("git log -1 --format=%an");

    commitAuthor.erase(std::remove(commitAuthor.begin(), commitAuthor.end(), '\n'),
                       commitAuthor.end());

    std::stringstream info;
    info << commitAuthor;
    return info.str();
}
std::string VersionGenerator::executeCommand(const char* cmd)
{
    std::array<char, 128> buffer;
    std::string result;
    std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(cmd, "r"), pclose);
    if (!pipe)
    {
        throw std::runtime_error("popen() failed!");
    }
    while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr)
    {
        result += buffer.data();
    }
    return result;
}
std::string VersionGenerator::getVersionFromGit()
{
    // Execute git command to get the current commit hash
    std::array<char, 128> buffer;
    std::string result;
    std::unique_ptr<FILE, decltype(&pclose)> pipe(popen("git rev-parse --short HEAD", "r"), pclose);
    if (!pipe)
    {
        throw std::runtime_error("popen() failed!");
    }
    while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr)
    {
        result += buffer.data();
    }
    // Remove newline character if present
    if (!result.empty() && result.back() == '\n')
    {
        result.pop_back();
    }
    return result;
}

std::string VersionGenerator::formatCommitDate(const std::string& gitDate)
{
    std::string formattedDate;
    struct tm tm;

    // 解析日期字符串
    if (strptime(gitDate.c_str(), "%a %b %d %H:%M:%S %Y %z", &tm) != nullptr)
    {
        // 转换为时间戳
        time_t rawtime = timegm(&tm);

        // 将时间戳格式化为ISO 8601标准时间格式
        char buffer[100];
        strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%S%z", gmtime(&rawtime));
        formattedDate = std::string(buffer);
    }
    else
    {
        std::cerr << "Failed to parse date string: " << gitDate << std::endl;
    }

    return formattedDate;
}