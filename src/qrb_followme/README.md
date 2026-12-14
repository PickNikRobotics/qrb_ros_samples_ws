# QRB Follow-Me (`qrb_followme`)

A MoveIt Pro-native reference application that integrates QRB YOLO person detection and OSNet People Re-ID with an RGB-D target-following Behavior Tree. The reusable plugins are in `qrb_behaviors` and `qrb_followme_behaviors`; this robot configuration package supplies the Objective, simulated person, and MuJoCo scene.

The pipeline consumes aligned depth and camera intrinsics, uses the Re-ID-selected 2D detection to estimate target distance and bearing, applies linear/angular PID control, and publishes `geometry_msgs/msg/TwistStamped` on `/cmd_vel`. See [`qrb_followme_simulation_design.md`](qrb_followme_simulation_design.md) for architecture and runtime setup.

## Build

From the configured workspace root, run:

```bash
moveit_pro build user_workspace
```

## Start scripts from container

```
docker exec -it  moveit_pro-runtime-1 /bin/bash

#find the followme_setup.sh and go to the direcory

cd /home/ubuntu/user_ws/src/qrb_followme/scripts/
```

### 1. Prepare OSNet

```bash
./followme_setup.sh prepare-osnet
```

This downloads:

`https://qaihub-public-assets.s3.us-west-2.amazonaws.com/qai-hub-models/models/osnet/releases/v0.63.0/osnet-qnn_dlc-float.zip`

It extracts `osnet.dlc`, invokes:

```bash
qnn-context-binary-generator \
  --backend /usr/lib/libQnnHtp.so \
  --model /usr/lib/libQnnModelDlc.so \
  --dlc_path "$(pwd)/osnet.dlc" \
  --binary_file osnet \
  --output_dir "$(pwd)" \
  --log_level debug \
  2>&1 | tee qnn_debug.log
```

and verifies `osnet.bin` exists. The diagnostic log is saved beside the DLC as `qnn_debug.log`.

**Important:** This is a **float DLC**. HTP graph composition may fail for unsupported precision/operators, or because the DLC was produced with an incompatible QAIRT version. A successful `.bin` generation is a prerequisite, not guaranteed by the download. If you see `Graph Compose failure`, check the log and use a compatible quantized W8A8 model/export as appropriate. Do not treat the intermediate `.bin` or a failed conversion as a valid context binary.

### 2. Prepare YOLO files

Follow the linked QRB ROS YOLOv8 documentation to obtain a model for the IQ-9075. Place both files at:

```text
~/user_ws/model/yolov8_detection_qcs9075.bin
~/user_ws/model/coco8.yaml
```

### 3. Check and start the ROS pipeline

```bash
./followme_setup.sh check
./followme_setup.sh start
./followme_setup.sh status
```

The script launches three processes in the background, with logs under `~/followme_logs/`:

1. `ros2 launch qrb_ros_people_reid qrb_sample_people_reid.launch.py reid_model_path:=/home/ubuntu/user_ws/model/osnet-qnn_dlc-float/osnet.bin`
2. `ros2 launch qrb_followme launch_qrb_ros_object_detect.py label_file:=./coco8.yaml  model:=./yolov8_detection_qcs9075.bin  score_thres:=0.4`
3. `ros2 run qrb_followme_behaviors followme_people_controller --ros-args -p movement_speed:=0.3`

The script sets `ADSP_LIBRARY_PATH=/usr/lib/dsp/cdsp;/usr/lib/dsp/cdsp1` for all child processes. If starting commands manually in separate terminals, export this variable in **each** terminal.

After checking that nodes are alive and the target robot's safety conditions are met, enable automatic mode:

```bash
./followme_setup.sh auto
# Equivalent:
ros2 topic pub --once /followme_person/control_mode std_msgs/msg/String "{data: 'auto'}"
```

**Safety:** `auto` may command physical robot movement. Keep the area clear, verify emergency stop and controller configuration, and test at low speed first.

Stop the processes started by the script:

```bash
./followme_setup.sh stop
```

## Compatibility

The detector and Re-ID inference remain separate ROS 2 processes. The Behavior Tree requires their configured topics/services, aligned RGB/depth geometry, and a base controller that accepts `TwistStamped`. The example currently uses a maximum linear speed of 0.45 m/s and an OSNet distance match threshold of 0.35.

The simulated-person controller moves a MuJoCo free body and is only available in the Simulator; it is not a hardware controller.
