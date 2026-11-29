#!/bin/bash
VERSION_FILE="$1"
GIT_COMMIT=$(git rev-parse --short HEAD)
GIT_BRANCH=$(git rev-parse --abbrev-ref HEAD)
VERSION="v${GIT_COMMIT}-${GIT_BRANCH}"

echo "#ifndef VERSION_H
#define VERSION_H

#define SOFTWARE_VERSION \"${VERSION}\"

#endif // VERSION_H" > "${VERSION_FILE}"
