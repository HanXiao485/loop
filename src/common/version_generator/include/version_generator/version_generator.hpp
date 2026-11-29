#ifndef VERSIONGENERATOR_VERSIONGENERATOR_HPP
#define VERSIONGENERATOR_VERSIONGENERATOR_HPP

#include <iostream>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <array>
#include <fstream>
#include <sstream>
#include <algorithm>  // for std::remove
#include <ctime>
#include <stdexcept>
#include "version_generator/version.h"

class VersionGenerator
{
public:
    VersionGenerator();
    std::string getSoftwareVersion();
    std::string getSoftwareBranch();
    std::string getSoftwareTag();
    std::string getSoftwarecommit();
    std::string getSoftwareDate();
    std::string getSoftwareAuthor();

private:
    std::string getVersionFromGit();
    std::string executeCommand(const char* cmd);
    std::string formatCommitDate(const std::string& gitDate);
};

#endif  // VERSIONGENERATOR_VERSIONGENERATOR_HPP
