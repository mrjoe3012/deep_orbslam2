#!/bin/bash
# packages binaries into portable directory and zipfile

set +x
set -e

version="${1}"
if [[ -z "${version}" ]]; then
    echo "VERSION NOT SET!"
    exit 1
fi
dir_name="orbslam2_portable_${version}"

cd /orbslam2
mkdir -p "${dir_name}"
cd "${dir_name}"

cp -r ../Examples ../lib .

files=()

# Collect executable files
while IFS= read -r -d '' file; do
    files+=("$file")
done < <(find . -type f -executable -print0)

# Manually add the library
# files+=("./lib/libORB_SLAM2.so")

# Iterate over the list
for file in "${files[@]}"; do
    parent=$(dirname "$file")
    # copy all libraries to current directory
    ldd "${file}" | awk '/=>/ {print $3}' | xargs cp -t "${parent}"
    if [[ -x ${file} ]]; then
        patchelf "${file}" --set-rpath '$ORIGIN'
    fi
done

# create zip file
cd ..
tar -czf "${dir_name}".tar.gz "${dir_name}"
echo "Done packaging ORBSLAM"
