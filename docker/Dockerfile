FROM ubuntu:22.04 AS base
ENV DEBIAN_FRONTEND=noninteractive
COPY docker/prerequisites.bash /
RUN /bin/bash /prerequisites.bash

FROM base AS build
ARG WORKERS=1
COPY Examples /orbslam2/Examples
COPY include /orbslam2/include
COPY src /orbslam2/src
COPY Thirdparty /orbslam2/Thirdparty
COPY Vocabulary /orbslam2/Vocabulary
COPY CMakeLists.txt /orbslam2/
COPY LICENSE.txt /orbslam2/
COPY README.md /orbslam2/
COPY docker/build.bash /
WORKDIR /orbslam2
RUN /bin/bash /build.bash $WORKERS

FROM build AS package
ARG VERSION=1.0
COPY docker/package.bash /
RUN /bin/bash /package.bash $VERSION

FROM build AS dataset
COPY kitti /kitti
