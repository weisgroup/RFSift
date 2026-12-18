---
venue: ICRA
year: 2021
repo: weisgroup__RFSift
url: https://github.com/weisgroup/RFSift
commit: f5c5004
paper: Conquering Textureless with RF-referenced Monocular Vision for MAV State Estimation
languages: C++, C
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/mynteye_stub/, docker/mynt_eye_ros_wrapper/, docker/demo/{run_demo.sh,make_uwb_bag.py,make_lowtex_bag.py,eval_ate.py,fetch_euroc.sh,remote_zip.py,asl_to_bag.py}
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: downloaded EuRoC V1_01_easy (ASL zip 1.15 GB range-extracted from the ETH Research Collection, converted to a rosbag; reused from an earlier replication); UWB range/AoA synthetic from ground truth
demo: EuRoC V1_01 left camera + IMU with one simulated UWB AoA anchor through vins_s_node (RFSift parameter reader) in the config's switch modes VINS / VINS+UWB / RFSift, on original and contrast-reduced images; ATE vs Vicon
run_command: docker build --progress=plain -t osrr/weisgroup__rfsift:demo . && docker run --rm --cpus=3 --name osrr_rfsift -e NVIDIA_VISIBLE_DEVICES=void -e ROS_MASTER_URI=http://localhost:11369 -v <data>:/data:ro -v <out>:/out -e OUT=/out osrr/weisgroup__rfsift:demo
result: partial
result_detail: "builds and runs all modes (nlink_parser gtest 2 passed; 1385 poses, 96% coverage each); ATE V1_01 VINS 0.165 m, VINS+UWB 1.661 m, RFSift 1.820 m; low-contrast images VINS 0.119 / VINS+UWB 2.657 / RFSift 2.454 m: UWB anchor pose initialised 2.4-9.2 m off from the short init window, so the paper's accuracy gain is not reproduced on this synthetic-UWB substitute; RESULT: PASS (pipeline)"
fixes: fetched missing git submodule nlink_unpack 6e6aed3 (matching vendored nlink_parser 03be9a2); LIBRARY_PATH for libserial from ros-melodic-serial; empty CMake package mynteye so vins_s_node is built with the RFSift parameter reader (generic reader ignores uwb_optimize/ekf/test_feature); stand-in /mynteye/get_info service serving EuRoC cam0 intrinsics (else the reader hardcodes MYNT EYE intrinsics); nlink_parser gtest needs a ROS master, run at demo time; UWB messages simulated from ground truth
image_size: 3.7 GB
build_minutes: 6
work_minutes: 105
date: "2026-12-17"
---

## Summary

RFSift is a VINS-Fusion fork that adds one UWB anchor/tag pair measuring range and angle of arrival
(Nooploop LinkTrack AoA): a `WirelessFactor` per sliding-window frame, an anchor pose estimated once at
visual-inertial initialization, an optional EKF update, and "RF-sifting" (only the 30 newest features with
the lowest reprojection error under the UWB-referenced poses enter the BA). The paper's hardware (MYNT EYE
S camera, UWB nodes, DJI M100) and recordings are not released.

The workspace builds in Docker (ROS Melodic) after fetching a missing git submodule and adding two small
stand-ins for the MYNT EYE SDK. The RFSift code path then runs on public EuRoC V1_01_easy (left camera +
IMU) with UWB range/AoA messages simulated from the Vicon ground truth for one anchor. All configurations of
the authors' switch table run to the end. The UWB-aided modes are much worse than plain VINS here
(ATE 1.66 / 1.82 m vs 0.165 m). The anchor pose is initialised only from the keyframes of the VINS
initialization window, where the MAV has moved little compared with the 6-7 m range. Its yaw and position
come out 2.4-9.2 m wrong, and the tight `uwb_dis_cov` (0.0004 m²) then pulls the trajectory towards that
wrong frame. The authors' instructions ask the operator to move the MAV around in front of the anchor at the
anchor's height during initialization, for up to a minute. EuRoC cannot reproduce that. So this is a
working build-and-run of the method with no reproduction of its accuracy claim: `partial`.

## Repository

- `vins_estimator/` (ROS package `vins`): VINS-Fusion plus UWB (`factor/wireless_factor.*`,
  `factor/initial_wireless_factor.*`, `Estimator::inputUWB/getUWBMeasurement/updateEKF`, RF-sifting in
  `Estimator::optimization()`); node `vins_s_node` subscribes `/nlink_linktrack_aoa_nodeframe0`.
- `vins_estimator/src/estimator/mynt_eye_ros_wrapper/get_calib_info.cpp`: the only parameter reader that
  reads the RFSift switches (`uwb`, `ekf`, `uwb_optimize`, `test_feature`, `rssi_threshold`, ...). It is
  compiled into `vins_s_node` only if `find_package(mynteye 2.3.3)` succeeds. It takes the camera
  intrinsics from the MYNT driver service `/mynteye/get_info`, falls back to hardcoded MYNT EYE
  intrinsics, ignores `cam0_calib`, and writes `device_params_*.yaml` next to the config.
- `nlink_parser/`: Nooploop driver (upstream nooploop-dev/nlink_parser 03be9a2 + a `rosTime` field), git
  submodule `nlink_unpack` not included.
- `camera_models/`, `loop_fusion/`, `global_fusion/`: VINS-Fusion; `config/mynteye-s/mynt_mono_config.yaml`
  holds the paper's switch table.
- No dataset, no tests other than the nlink_parser gtest. C++ (C for nlink_unpack), ROS Kinetic/Melodic.

## Steps

1. Read README, CMake files and estimator sources. Found that without the MYNT-EYE-S-SDK, `vins_s_node`
   links `vins_lib`, whose `readParameters()` reads only `uwb`. So `uwb_optimize`, `ekf` and
   `test_feature` stay 0 and the RFSift additions are inert. The SDK path does not call any SDK
   function: it only needs the CMake package and talks to a ROS service through a vendored `GetInfo.h`.
2. `Dockerfile` on `ros:melodic-perception-bionic`, apt Ceres 1.13, `ros-melodic-serial`, `catkin_make -j3`.
   - Build 1: `Cannot find source file: src/utils/nlink/nlink_unpack/nlink_utils.c`. The submodule is
     missing. Diffing against upstream nlink_parser history: the vendored copy is 03be9a2 (only
     `LinktrackAoaNodeframe0.msg` and `linktrack_aoa/init.cpp` differ, for `rosTime`). Its submodule
     pointer is nlink_unpack 6e6aed3, which is now fetched as a GitHub archive with `ADD`.
   - Build 2: `/usr/bin/ld: cannot find -lserial`. nlink_parser links a bare `serial` (the README
     installs wjwwood/serial to /usr/local). Fixed with `LIBRARY_PATH=/opt/ros/melodic/lib`.
   - Build 3: `catkin_make run_tests_nlink_parser` hung with `Failed to contact master`. The gtest calls
     `ros::init` + `NodeHandle`. The test is now only built in the image and run by `run_demo.sh` after
     `roscore`: `[  PASSED  ] 2 tests`.
   - `docker/mynteye_stub/mynteyeConfig.cmake` defines an empty INTERFACE target `mynteye` (CMake prints
     `MYNT-EYE-S-SDK found.`), so `vins_s_node` gets the RFSift reader.
   - `docker/mynt_eye_ros_wrapper` holds the `GetInfo.srv` type, with the same definition and MD5 as the
     vendored header, and `calib_info_server.py`. The server answers IMG_INTRINSICS from
     `config/euroc/cam0_pinhole.yaml`. The node logs `use cam info readings` and writes EuRoC
     intrinsics to `device_params_left.yaml`.
   - Builds with 3 jobs; containers run with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`. Final user
     is non-root (`rfsift`, uid 1000).
3. Demo (`docker/demo/run_demo.sh`). EuRoC V1_01_easy bag and GT reused from an earlier replication
   (fetch/convert scripts copied from our VINS-Mono replication).
   - `make_uwb_bag.py` writes `LinktrackAoaNodeframe0` at 50 Hz from GT using the WirelessFactor model
     `p = a + R_a·dis·(cos θ, sin θ, 0)`: 3D range + 0.05 m noise, AoA + 2° noise, fpRssi -80 dBm
     (> -93 threshold). The anchor sits 2 m beyond the trajectory's -y edge, facing +y. It starts
     5 s before GT and is written 20 ms early, so each image finds a sample.
   - The config uses the EuRoC mono values plus the switch table:
     `vins` = uwb 0; `vinsuwb` = uwb/ekf/uwb_optimize 1, test_feature 0; `rfsift` = all 1,
     test_feature_num 30.
   - `make_lowtex_bag.py` is a crude textureless proxy: contrast gain 0.15 + noise σ = 2.
   - `eval_ate.py` computes SE3-aligned ATE and maps the estimated anchor into the Vicon frame with the
     same alignment.
4. First runs, with the anchor at mean flight height:
   - `rfsift`: ATE 1.89 m.
   - Noise-free UWB `rfsift`: 0.876 m.
   - `vinsuwb`: 0.192 m.
   - `vins`: 0.165 m.

   The anchor was initialised at the right distance but the wrong bearing: (-6.65, 0.55) noisy and
   (-5.83, -3.26) noise-free, vs about (-2.4, -6.2) true in the VIO frame. The code fixes the anchor's
   z to the VIO origin, which matches the README's "same height as the anchor". So for the final runs
   the anchor is placed at the MAV's initial height. That did not help: `vinsuwb` became 1.66 m. The
   result depends strongly on the ill-conditioned initial anchor fit.
5. Final runs: `TEXTURE=orig` and `TEXTURE=low` in two parallel containers (about 8 min each at bag
   rate 1.0). A final `MODES="vins rfsift" TEXTURE=orig` rerun on the final image gave identical numbers.

## Result

```
[demo] nlink_parser gtest: [  PASSED  ] 2 tests.
[uwb] anchor (Vicon frame) 0.39 -4.49 0.95, yaw 90 deg; 7428 msgs at 50 Hz; range 2.19..7.92 m, AoA -31.8..50.9 deg; noise 0.050 m / 2.0 deg
[demo] === V1_01_easy texture=orig mode=rfsift (bag rate 1.0) ===
[demo] use cam info readings
[demo] UWB anchor initialised at (estimator frame):  -6.63981  0.53796        0
[demo] uwb residual blocks: 1395, 'wait for uwb': 10, failure detections: 0
[eval] orig_vins              poses  1385  ATE 0.165 m  max 0.305 m  coverage 96%
[eval] orig_vinsuwb           UWB anchor estimate (aligned) [-1.35 -2.86  1.3 ] vs true [ 0.39 -4.49  0.95]: horizontal error 2.39 m
[eval] orig_vinsuwb           poses  1385  ATE 1.661 m  max 4.040 m  coverage 96%
[eval] orig_rfsift            UWB anchor estimate (aligned) [-4.06 -4.92 -0.  ] vs true [ 0.39 -4.49  0.95]: horizontal error 4.47 m
[eval] orig_rfsift            poses  1385  ATE 1.820 m  max 3.207 m  coverage 96%
[eval] low_vins               poses  1337  ATE 0.119 m  max 0.482 m  coverage 93%
[eval] low_vinsuwb            UWB anchor estimate (aligned) [-8.18 -1.09  2.88] vs true [ 0.39 -4.49  0.95]: horizontal error 9.22 m
[eval] low_vinsuwb            poses  1337  ATE 2.657 m  max 5.189 m  coverage 93%
[eval] low_rfsift             UWB anchor estimate (aligned) [-1.63 -6.61 -0.59] vs true [ 0.39 -4.49  0.95]: horizontal error 2.92 m
[eval] low_rfsift             poses  1337  ATE 2.454 m  max 5.542 m  coverage 93%
[demo] orig: ATE VINS 0.165 m -> vinsuwb 1.661 m (+910%): lower error than VINS NOT reproduced
[demo] orig: ATE VINS 0.165 m -> rfsift 1.820 m (+1006%): lower error than VINS NOT reproduced
[demo] low: ATE VINS 0.119 m -> vinsuwb 2.657 m (+2135%): lower error than VINS NOT reproduced
[demo] low: ATE VINS 0.119 m -> rfsift 2.454 m (+1964%): lower error than VINS NOT reproduced
[demo] RESULT: PASS
```

`RESULT: PASS` here only means that every configuration produced a trajectory over more than 80 % of the
sequence. The paper reports centimetre-level accuracy in textureless scenes on its own unreleased
recordings. That claim is not reproduced.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/weisgroup__RFSift.git
cd weisgroup__RFSift
docker/demo/fetch_euroc.sh <data> V1_01_easy          # -> <data>/EuRoC/V1_01_easy/mav0/... (1.15 GB zip)
docker build --progress=plain -t osrr/weisgroup__rfsift:demo .
docker run --rm --cpus=3 --name osrr_rfsift -e NVIDIA_VISIBLE_DEVICES=void \
  -e ROS_MASTER_URI=http://localhost:11369 -v <data>:/data:ro -v <out>:/out -e OUT=/out \
  osrr/weisgroup__rfsift:demo
```
`<out>` must be writable by uid 1000. Without `<data>/bags/V1_01_easy.bag`, the bag is first converted
into `<out>/bags/`. Options: `-e MODES="vins rfsift"`, `-e TEXTURE=orig`, `-e RATE=0.5`,
`-e UWB_SIGMA_R=0 -e UWB_SIGMA_A=0` (noise-free UWB), `-e UWB_COV=...`. Runtime is about 2.5 min per
configuration at rate 1.0, 6 configurations by default. The low-texture bag takes about 1 GB in `<out>`.

## Limitations / notes

- The UWB data is simulated, and so is the "low texture" proxy. Contrast reduction does not hurt
  VINS-Fusion (ATE 0.119 m, better than the original images), because `goodFeaturesToTrack` uses a
  relative threshold. It is therefore not a textureless scene, and the setting where RF-sifting is
  meant to help is not exercised.
- Anchor initialization (`visualInitialAlign`) uses only the keyframes of the VINS initialization. The
  anchor's z is frozen at the VIO origin (the Jacobian covers x, y only), and `uwb_dis_cov` = 0.0004
  (σ = 2 cm) is tight. With small initial motion the anchor yaw is poorly observable, and the wrong anchor
  then distorts the trajectory. Results swing with the anchor geometry: VINS+UWB went from 0.19 m (anchor
  at mean height) to 1.66 m (anchor at initial height).
- `double2vector()` (VINS-Fusion) re-anchors the window to the first frame's pre-optimization yaw and
  position after every solve, which partly cancels absolute UWB corrections.
- Points that may be useful upstream: the nlink_unpack submodule is missing; the RFSift switches are read
  only when the MYNT SDK is installed, and are silently ignored otherwise; intrinsics are hardcoded when
  the MYNT driver is absent (`cam0_calib` is ignored); `rosNodeTest.cpp` crops every image to the top 72 %
  (hardware-specific, applied to any dataset); the nlink_parser gtest needs a running master.
- Upstream tracked files were not modified. The MYNT stand-ins are under `docker/` only.
- Outputs were kept in a local scratch folder (`run_orig`, `run_low`, `final`: vio.csv, per-run config,
  vins.log), with the build logs `build*.log` next to them. CPU-only; no GPU
  used.

## Reviewer note (2026-12-17)

Checked in the source and logs:
- nlink_parser/CMakeLists.txt:80-81 compiles `src/utils/nlink/nlink_unpack/*.c`, but no nlink_unpack directory is in the repo and there is no .gitmodules, so the submodule content really is missing.
- vins_estimator/CMakeLists.txt:9-18 and :85 look for mynteye/mynteyed QUIETly and enable the RFSift reader only if they are found, which justifies the empty stub package.
- rosNodeTest.cpp:89 crops images to `0.72 * height`.
- final.log shows VINS ATE 0.165 m and RFSift 1.820 m, says "lower error than VINS NOT reproduced", and gives a horizontal anchor estimate error of 4.47 m. `[demo] RESULT: PASS` refers only to the pipeline running.
- The earlier logs (run_orig, tA, tB) show RFSift between 0.876 and 1.891 m depending on anchor placement, which confirms that the result depends on the anchor geometry.

The result stays partial: the pipeline runs end to end, but on EuRoC with simulated UWB as a stand-in for the paper's non-public hardware and recordings, and the paper's accuracy gain is not reproduced. This doesn't refute the paper, because the initialisation movement the README requires can't be done with EuRoC.
