#!/bin/bash
set -x
set -euo pipefail

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]

Options:
  --viewer         Enable orbslam viewer
  --dataset-dir    Path to custom Kobuki dataset directory
  --config         Path to stereo config yaml
  --skip-alg       Comma separated list of algorithms to skip (i.e. 'ORB,SIFT')
  --skip-seq       Comma separated list of sequences to skip (i.e. 'fig8_1_rl,slalom_1_rl')
  -h, --help       Show this help message
EOF
}

VIEWER_ENABLED=0
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
STARTDIR="${PWD}"
REPO_DIR="${SCRIPT_DIR}/.."
EXAMPLES_DIR="${REPO_DIR}/Examples"
STEREO_DIR="${EXAMPLES_DIR}/Stereo"
SLAM_EXEC="${STEREO_DIR}/stereo_kitti"

DATASET_DIR="/kobuki_diss_datasets/sequences"
CUSTOM_CONFIG="${STEREO_DIR}/KOBUKI-ZED2.yaml"

VOCAB_DIR="${REPO_DIR}/Vocabulary"
ORB_VOCAB="${VOCAB_DIR}/ORBvoc.txt"
SUPERPOINT_VOCAB="${VOCAB_DIR}/SuperpointVOC.txt"
SIFT_VOCAB="${VOCAB_DIR}/SIFTVOC.txt"
SILK_VOCAB="${VOCAB_DIR}/SiLKVOC.txt"
R2D2_VOCAB="${VOCAB_DIR}/R2D2VOC.txt"

ALGS=("ORB" "ORB_CV" "SIFT" "Superpoint" "SiLK" "R2D2")
SEQUENCES=(
  "ccw_circle_2_rl"
  "ccw_circle_2_strobe"
  "fig8_1_offon"
  "fig8_1_rl"
  "fig8_1_strobe"
  "fig8_1_strobe2"
  "slalom_1_offon"
  "slalom_1_rl"
)

PYSERVER_LOGFILE="server.log"
SKIP_ALG=""
SKIP_SEQ=""

timestamp=$(date +'%d_%m_%Y_%H_%M_%S')
exp_dir="experiment_${timestamp}"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --viewer)
            VIEWER_ENABLED=1
            shift
            ;;
        --dataset-dir)
            if [[ -n "${2:-}" ]]; then
                DATASET_DIR="$2"
                shift 2
            else
                echo "Error: --dataset-dir requires a directory argument." >&2
                exit 1
            fi
            ;;
        --config)
            if [[ -n "${2:-}" ]]; then
                CUSTOM_CONFIG="$2"
                shift 2
            else
                echo "Error: --config requires a file argument." >&2
                exit 1
            fi
            ;;
        --skip-alg)
            if [[ -n "${2:-}" ]]; then
                SKIP_ALG=",${2},"
                shift 2
            else
                echo "Error: --skip-alg requires an argument." >&2
                exit 1
            fi
            ;;
        --skip-seq)
            if [[ -n "${2:-}" ]]; then
                SKIP_SEQ=",${2},"
                shift 2
            else
                echo "Error: --skip-seq requires an argument." >&2
                exit 1
            fi
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage
            exit 1
            ;;
    esac
done

if [[ ! -d "${DATASET_DIR}" ]]; then
    echo "Dataset directory does not exist: ${DATASET_DIR}" >&2
    exit 1
fi

if [[ ! -f "${CUSTOM_CONFIG}" ]]; then
    echo "Config file does not exist: ${CUSTOM_CONFIG}" >&2
    exit 1
fi

if [[ ! -x "${SLAM_EXEC}" ]]; then
    echo "SLAM executable not found or not executable: ${SLAM_EXEC}" >&2
    exit 1
fi

if [[ -e "${exp_dir}" ]]; then
    echo "Experiment directory already exists!"
    exit 1
fi

mkdir "${exp_dir}"
cd "${exp_dir}"

for alg in "${ALGS[@]}"; do
    if [[ "${SKIP_ALG}" == *",${alg},"* ]]; then
        echo "Skipping algorithm '${alg}'"
        continue
    fi

    case "${alg}" in
        ORB|ORB_CV)
            VOCAB="${ORB_VOCAB}"
            ;;
        SIFT)
            VOCAB="${SIFT_VOCAB}"
            ;;
        Superpoint)
            VOCAB="${SUPERPOINT_VOCAB}"
            ;;
        SiLK)
            VOCAB="${SILK_VOCAB}"
            ;;
        R2D2)
            VOCAB="${R2D2_VOCAB}"
            ;;
        *)
            echo "ERROR alg='${alg}'" >&2
            exit 1
            ;;
    esac

    for seq_name in "${SEQUENCES[@]}"; do
        if [[ "${SKIP_SEQ}" == *",${seq_name},"* ]]; then
            echo "Skipping sequence '${seq_name}'"
            continue
        fi

        seq_dir="${DATASET_DIR}/${seq_name}"
        if [[ ! -d "${seq_dir}" ]]; then
            echo "Skipping missing sequence directory '${seq_dir}'"
            continue
        fi

        result_dir="${alg}_${seq_name}"
        mkdir -p "${result_dir}"

        "${SLAM_EXEC}" "${VOCAB}" "${CUSTOM_CONFIG}" "${seq_dir}" "${alg}" "${VIEWER_ENABLED}" > "${result_dir}/slam.out" 2> "${result_dir}/slam.err"

        shopt -s nullglob
        for f in *.txt *.csv; do
            mv "$f" "${result_dir}/"
        done
        shopt -u nullglob

        if [[ -f "${PYSERVER_LOGFILE}" ]]; then
            mv "${PYSERVER_LOGFILE}" "${result_dir}/"
        fi
    done
done

cd "${STARTDIR}"
