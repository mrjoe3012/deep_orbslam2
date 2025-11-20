#!/bin/bash
set +x
set -e

export MAKEFLAGS="-j${1}"

cd Thirdparty

# build Pangolin
cd Pangolin-0.6
rm -rf build
mkdir build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DOpenGL_GL_PREFERENCE=LEGACY
cd build
make
make install
cd ../../

# build DBoW2
cd DBoW2
rm -rf build
mkdir build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cd build
make
make install
cd ../../

# build g2o
cd g2o
rm -rf build
mkdir build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cd build
make
cd ../../../

# unpack vocab
cd Vocabulary/
rm *.txt
tar -xf ORBvoc.txt.tar.gz
cd ../

# build orbslam
rm -rf build
mkdir build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
make
