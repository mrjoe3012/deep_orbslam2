#!/bin/bash
set -x
set -e


usage() {
    cat <<EOF
Usage: $(basename "$0") [options]

Options:
  --viewer        Enable orbslam viewer
  --kitti-dir     Path to KITTI dataset directory
  --skip-alg      Comma seperated list of algorithms to skip (i.e. 'ORB,SIFT')
  --skip-seq      Comma seperated list of sequences to skip (i.e. '00,01,02')
  -h, --help      Show this help message
EOF
}

VIEWER_ENABLED=0
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
STARTDIR="${PWD}"
REPO_DIR="${SCRIPT_DIR}/.."
EXAMPLES_DIR="${REPO_DIR}/Examples"
STEREO_DIR="${EXAMPLES_DIR}/Stereo"
SLAM_EXEC="${EXAMPLES_DIR}/Stereo/stereo_kitti"
KITTI_DIR="/joe_kitti"

VOCAB_DIR="${REPO_DIR}/Vocabulary"
ORB_VOCAB="${VOCAB_DIR}/ORBvoc.txt"
SUPERPOINT_VOCAB="${VOCAB_DIR}/SuperpointVOC.txt"
SIFT_VOCAB="${VOCAB_DIR}/SIFTVOC.txt"
SILK_VOCAB="${VOCAB_DIR}/SiLKVOC.txt"
R2D2_VOCAB="${VOCAB_DIR}/R2D2VOC.txt"
ALGS=("ORB" "ORB_CV" "SIFT" "Superpoint" "SiLK" "R2D2")
PYSERVER_LOGFILE="server.log"

CONFIG0_2="${STEREO_DIR}/KITTI00-02.yaml"
CONFIG3_3="${STEREO_DIR}/KITTI03.yaml"
CONFIG4_12="${STEREO_DIR}/KITTI04-12.yaml"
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
        --kitti-dir)
            if [[ -n $2 ]]; then
                KITTI_DIR="$2"
                shift 2
            else
                echo "Error: --kitti-dir requires a file argument." >&2
                exit 1
            fi
            ;;
        --skip-alg)
          if [[ -n $2 ]]; then
            SKIP_ALG=",${2},"
            shift 2;
          else
            echo "Error: --skip-alg requires an argument." >&2
            exit 1
          fi
          ;;
        --skip-seq)
          if [[ -n $2 ]]; then
            SKIP_SEQ=",${2},"
            shift 2;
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
      echo "ERROR alg='${alg}'"
      exit 1
      ;;
  esac
  for seq_dir in "${KITTI_DIR}"/sequences/*; do
    seq_dir_basename=$(basename "${seq_dir}")
    if [[ "${SKIP_SEQ}" == *",${seq_dir_basename},"* ]]; then
      echo "Skipping sequence '${seq_dir}'"
      continue
    fi
    seq_num=$((10#${seq_dir_basename}))
    if [[ "${seq_num}" -ge 0 && "${seq_num}" -lt 3 ]]; then
      CONFIG="${CONFIG0_2}"
    elif [[ "${seq_num}" -eq 3 ]]; then
      CONFIG="${CONFIG3_3}"
    elif [[ "${seq_num}" -ge 4 && "${seq_num}" -lt 13 ]]; then
      CONFIG="${CONFIG4_12}"
    else
      echo "Skipping over sequence without config file '${seq_dir}'"
      continue
    fi
    result_dir="${alg}_${seq_dir_basename}"
    mkdir "${result_dir}"
    "${SLAM_EXEC}" "${VOCAB}" "${CONFIG}" "${seq_dir}" "${alg}" "${VIEWER_ENABLED}" > slam.out 2> slam.err
    mv *.txt *.csv slam.out slam.err "${result_dir}/"
    # server.log isn't created for ORB and SIFT
    # if [[ -f "${PYSERVER_LOGFILE}" ]]; then # TODO: test
    #   mv "${PYSERVER_LOGFILE}" "${result_dir}/"
    # fi
  done
done

cd "${STARTDIR}"
