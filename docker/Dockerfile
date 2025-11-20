ARG WORKERS=1

FROM ubuntu:22.04 AS base
ENV DEBIAN_FRONTEND=noninteractive
COPY . /orbslam2
COPY docker/build.bash /
COPY docker/prerequisites.bash /
WORKDIR /orbslam2
RUN /bin/bash /prerequisites.bash

# FROM base AS build
# RUN /bin/bash /build.bash $WORKERS
