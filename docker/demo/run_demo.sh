#!/bin/bash
# RFSift headless demo (replication): EuRoC left camera + IMU, UWB range/AoA simulated from ground truth,
# RFSift estimator (vins_s_node, RFSift parameter reader) in the switch configurations of the authors'
# config file, on the original images and on contrast-reduced ("low texture") images. Prints ATE per run
# and "[demo] RESULT: PASS|FAIL".
#   /data : EuRoC/<SEQ>/mav0/... (ASL, needs state_groundtruth_estimate0) and optionally bags/<SEQ>.bag
#   $OUT  : results (default: a new temporary directory)
# Env: SEQ (V1_01_easy), MODES ("vins vinsuwb rfsift"), TEXTURE ("orig low"), RATE (1.0),
#      UWB_RATE (50 Hz), UWB_SIGMA_R (0.05 m), UWB_SIGMA_A (2 deg), UWB_COV (uwb_dis_cov, 0.0004 as in
#      the authors' config), LOW_GAIN (0.15), LOW_NOISE (2.0)
set -e
SEQ=${SEQ:-V1_01_easy}
MODES=${MODES:-vins vinsuwb rfsift}
TEXTURE=${TEXTURE:-orig low}
RATE=${RATE:-1.0}
OUT=${OUT:-$(mktemp -d)}
DATA=${DATA:-/data}
DEMO=/opt/demo
SRC=/catkin_ws/src/RFSift
GT=$DATA/EuRoC/$SEQ/mav0/state_groundtruth_estimate0/data.csv
mkdir -p "$OUT"
export ROS_HOME=$OUT/ros
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash

if [ ! -s "$GT" ]; then
  echo "[demo] missing $GT (run docker/demo/fetch_euroc.sh <data> $SEQ)"
  echo "[demo] RESULT: FAIL"
  exit 1
fi
BAG=$DATA/bags/$SEQ.bag
if [ ! -s "$BAG" ]; then
  BAG=$OUT/bags/$SEQ.bag
  mkdir -p "$OUT/bags"
  [ -s "$BAG" ] || python "$DEMO/asl_to_bag.py" "$DATA/EuRoC/$SEQ" "$BAG"
fi

roscore -p "${ROS_MASTER_URI##*:}" > "$OUT/roscore.log" 2>&1 &
ROSCORE=$!
CALIB=
cleanup() { kill $CALIB "$ROSCORE" 2>/dev/null || true; wait 2>/dev/null || true; }
trap cleanup EXIT
sleep 4

# Upstream unit test of the UWB driver's frame parser (LinkTrack / TOFSense sample frames).
if /catkin_ws/devel/lib/nlink_parser/nlink_parser-test > "$OUT/nlink_parser_test.log" 2>&1; then
  echo "[demo] nlink_parser gtest: $(grep -E '\[  PASSED  \]' "$OUT/nlink_parser_test.log")"
else
  echo "[demo] nlink_parser gtest FAILED (see $OUT/nlink_parser_test.log)"
fi

python "$DEMO/make_uwb_bag.py" "$GT" "$OUT/uwb_$SEQ.bag" "${UWB_RATE:-50}" "${UWB_SIGMA_R:-0.05}" "${UWB_SIGMA_A:-2.0}"
if [[ " $TEXTURE " == *" low "* ]] && [ ! -s "$OUT/lowtex_$SEQ.bag" ]; then
  python "$DEMO/make_lowtex_bag.py" "$BAG" "$OUT/lowtex_$SEQ.bag" "${LOW_GAIN:-0.15}" "${LOW_NOISE:-2.0}"
fi

# Stand-in for the MYNT EYE driver's calibration service: answers with the EuRoC cam0 pinhole model.
rosrun mynt_eye_ros_wrapper calib_info_server.py _left_yaml:="$SRC/config/euroc/cam0_pinhole.yaml" \
  > "$OUT/calib_server.log" 2>&1 &
CALIB=$!
sleep 3

write_config() {  # dir uwb ekf uwb_optimize test_feature
  cat > "$1/rfsift.yaml" <<EOF
%YAML:1.0
# EuRoC cam0 + imu0 (values of config/euroc/euroc_mono_imu_config.yaml) with the RFSift switches of
# config/mynteye-s/mynt_mono_config.yaml
imu: 1
num_of_cam: 1
imu_topic: "/imu0"
image0_topic: "/cam0/image_raw"
image1_topic: "/cam1/image_raw"
output_path: "$1"
cam0_calib: "cam0_pinhole.yaml"
image_width: 752
image_height: 480
estimate_extrinsic: 0
body_T_cam0: !!opencv-matrix
   rows: 4
   cols: 4
   dt: d
   data: [0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975,
           0.999557249008, 0.0149672133247, 0.025715529948,  -0.064676986768,
           -0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949,
           0, 0, 0, 1]
multiple_thread: 1
max_cnt: 150
min_dist: 30
freq: 10
F_threshold: 1.0
show_track: 0
flow_back: 1
max_solver_time: 0.04
max_num_iterations: 8
keyframe_parallax: 10.0
acc_n: 0.1
gyr_n: 0.01
acc_w: 0.001
gyr_w: 0.0001
g_norm: 9.81007
estimate_td: 0
td: 0.0
uwb: $2
ekf: $3
uwb_dis_cov: ${UWB_COV:-0.0004}
rssi_threshold: -93.0
uwb_optimize: $4
vision_optimize: 1
imu_optimize: 1
margin_optimize: 1
test_feature: $5
test_feature_num: 30
EOF
}

: > "$OUT/eval.txt"
for TEX in $TEXTURE; do
  if [ "$TEX" = low ]; then PLAY=$OUT/lowtex_$SEQ.bag; else PLAY=$BAG; fi
  for MODE in $MODES; do
    RUN=$OUT/${TEX}_${MODE}
    rm -rf "$RUN"; mkdir -p "$RUN"
    case $MODE in
      vins)    write_config "$RUN" 0 0 0 0 ;;
      vinsuwb) write_config "$RUN" 1 1 1 0 ;;
      rfsift)  write_config "$RUN" 1 1 1 1 ;;
      *) echo "[demo] unknown mode $MODE"; exit 1 ;;
    esac
    echo "[demo] === $SEQ texture=$TEX mode=$MODE (bag rate $RATE) ==="
    rosrun vins vins_s_node "$RUN/rfsift.yaml" > "$RUN/vins.log" 2>&1 &
    VINS=$!
    sleep 3
    rosbag play -q -r "$RATE" "$PLAY" "$OUT/uwb_$SEQ.bag" \
      --topics /cam0/image_raw /imu0 /nlink_linktrack_aoa_nodeframe0 > "$RUN/play.log" 2>&1
    sleep 3
    kill -INT "$VINS" 2>/dev/null || true
    wait "$VINS" 2>/dev/null || true
    grep -m1 "use default cam info\|use cam info readings" "$RUN/vins.log" | sed 's/^/[demo] /' || true
    if grep -q "wireless node 0 position" "$RUN/vins.log"; then
      grep -m1 -A2 'wireless node 0 position' "$RUN/vins.log" | sed 's/.*://' | tr '\n' ' ' > "$RUN/anchor_est.txt"
      echo "[demo] UWB anchor initialised at (estimator frame): $(cat "$RUN/anchor_est.txt")"
    fi
    echo "[demo] uwb residual blocks: $(grep -c 'Adding uwb residual block' "$RUN/vins.log" || true)," \
         "'wait for uwb': $(grep -c 'wait for uwb' "$RUN/vins.log" || true)," \
         "failure detections: $(grep -c 'failure detection' "$RUN/vins.log" || true)"
    python "$DEMO/eval_ate.py" "${TEX}_${MODE}" "$RUN/vio.csv" "$GT" \
      "$OUT/uwb_$SEQ.bag.anchor.txt" "$RUN/anchor_est.txt" | tee -a "$OUT/eval.txt"
  done
done

echo "[demo] ==== summary ($SEQ) ===="
grep '^\[eval\]' "$OUT/eval.txt"
python - "$OUT/eval.txt" <<'EOF'
import sys
res = {}
for line in open(sys.argv[1]):
    if line.startswith('EVAL|'):
        f = line.strip().split('|')
        kv = dict(x.split('=') for x in f[2:])
        res[f[1]] = (float(kv['ate']), float(kv['cover']))
# PASS = every configuration produced a trajectory over > 80 % of the sequence (pipeline check).
# The paper's claim (UWB fusion / RF-sifting lowers the error) is reported separately.
ok = bool(res) and all(c > 0.8 and a == a for a, c in res.values())
for tex in ('orig', 'low'):
    a = res.get(tex + '_vins')
    for mode in ('vinsuwb', 'rfsift'):
        b = res.get(tex + '_' + mode)
        if a and b:
            print('[demo] %s: ATE VINS %.3f m -> %s %.3f m (%+.0f%%): lower error than VINS %s'
                  % (tex, a[0], mode, b[0], 100 * (b[0] - a[0]) / a[0],
                     'REPRODUCED' if b[0] < a[0] else 'NOT reproduced'))
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
EOF
