#!/bin/bash
set -x
set -e

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]

Options:
  --viewer         Enable ORB-SLAM viewer
  --euroc-dir      Path to EuRoC dataset directory (containing MH_01_easy, V1_01_easy, ...)
  --skip-alg       Comma separated list of algorithms to skip (i.e. 'ORB,SIFT')
  --skip-seq       Comma separated list of sequences to skip (i.e. 'MH_01_easy,V1_01_easy')
  -h, --help       Show this help message
EOF
}

VIEWER_ENABLED=0
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
STARTDIR="${PWD}"
REPO_DIR="${SCRIPT_DIR}/.."
EXAMPLES_DIR="${REPO_DIR}/Examples"
STEREO_DIR="${EXAMPLES_DIR}/Stereo"
SLAM_EXEC="${STEREO_DIR}/stereo_euroc"
EUROC_DIR="/joe_euroc"

VOCAB_DIR="${REPO_DIR}/Vocabulary"
ORB_VOCAB="${VOCAB_DIR}/ORBvoc.txt"
SUPERPOINT_VOCAB="${VOCAB_DIR}/SuperpointVOC.txt"
SIFT_VOCAB="${VOCAB_DIR}/SIFTVOC.txt"
SILK_VOCAB="${VOCAB_DIR}/SiLKVOC.txt"
R2D2_VOCAB="${VOCAB_DIR}/R2D2VOC.txt"
ALGS=("ORB" "ORB_CV" "SIFT" "Superpoint" "SiLK" "R2D2")
PYSERVER_LOGFILE="server.log"

# Single config for all EuRoC sequences
EUROC_CONFIG="/source/Examples/Stereo/EuRoC.yaml"

# All EuRoC sequences we care about
SEQUENCES=(
  "MH_01_easy"
  "MH_02_easy"
  "MH_03_medium"
  "MH_04_difficult"
  "MH_05_difficult"
  "V1_01_easy"
  "V1_02_medium"
  "V1_03_difficult"
  "V2_01_easy"
  "V2_02_medium"
  "V2_03_difficult"
)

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
        --euroc-dir)
            if [[ -n $2 ]]; then
                EUROC_DIR="$2"
                shift 2
            else
                echo "Error: --euroc-dir requires a directory argument." >&2
                exit 1
            fi
            ;;
        --skip-alg)
            if [[ -n $2 ]]; then
                SKIP_ALG=",${2},"
                shift 2
            else
                echo "Error: --skip-alg requires an argument." >&2
                exit 1
            fi
            ;;
        --skip-seq)
            if [[ -n $2 ]]; then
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
      echo "ERROR: unknown alg='${alg}'"
      exit 1
      ;;
  esac

  for seq_name in "${SEQUENCES[@]}"; do
    if [[ "${SKIP_SEQ}" == *",${seq_name},"* ]]; then
      echo "Skipping sequence '${seq_name}'"
      continue
    fi

    seq_path="${EUROC_DIR}/${seq_name}"
    if [[ ! -d "${seq_path}" ]]; then
      echo "Warning: sequence path not found, skipping: '${seq_path}'"
      continue
    fi

    result_dir="${alg}_${seq_name}"
    mkdir "${result_dir}"

    "${SLAM_EXEC}" "${VOCAB}" "${EUROC_CONFIG}" "${seq_path}" "${alg}" "${VIEWER_ENABLED}" > slam.out 2> slam.err

    mv *.txt *.csv slam.out slam.err "${result_dir}/" || true
    # If you want to also move server.log when present, uncomment:
    # if [[ -f "${PYSERVER_LOGFILE}" ]]; then
    #   mv "${PYSERVER_LOGFILE}" "${result_dir}/"
    # fi
  done
done

cd "${STARTDIR}"
