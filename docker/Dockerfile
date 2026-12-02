# Dev/test image for sort-mpc-nav: ROS 2 Humble + RealSense driver + RViz2
# + YOLOv8 (person boxes) + RTMPose via MMPose, pinned like pioneer_humanoid's perception image.
#
# Build (from the repo root):  docker build -t sort-mpc-nav:humble docker/
#
# PyTorch and mmcv are the CUDA 12.1 builds, so the models use an NVIDIA GPU when the container
# gets one (docker/run.sh passes --gpus all if the NVIDIA Container Toolkit is set up) and fall
# back to the CPU otherwise. For a smaller CPU-only image: --build-arg TORCH_VARIANT=cpu
FROM ros:humble-ros-base
ARG TORCH_VARIANT=cu121
ENV NVIDIA_VISIBLE_DEVICES=all NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics

RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip wget \
      ros-humble-cv-bridge ros-humble-message-filters ros-humble-tf2-ros \
      ros-humble-realsense2-camera ros-humble-rviz2 \
    && rm -rf /var/lib/apt/lists/*

# PyTorch + MMPose for RTMPose
RUN pip3 install --no-cache-dir torch==2.1.0 torchvision==0.16.0 \
      --index-url https://download.pytorch.org/whl/${TORCH_VARIANT}
RUN pip3 install --no-cache-dir mmcv==2.1.0 \
      -f https://download.openmmlab.com/mmcv/dist/${TORCH_VARIANT}/torch2.1.0/index.html
RUN pip3 install --no-cache-dir mmpose==1.3.2 mmdet==3.3.0 --no-deps && \
    pip3 install --no-cache-dir pycocotools shapely terminaltables munkres json_tricks tqdm
RUN find /usr/local/lib/python3.10/dist-packages/mmpose/ -name "*.py" -exec sed -i \
      's/from xtcocotools/from pycocotools/g;s/import xtcocotools/import pycocotools/g' {} +

# YOLO, SORT/MPC deps, rtmlib (ONNX RTMPose backend, no mmcv needed) and pytest.
# Pinned back last: numpy 1.x (cv_bridge and torch 2.1 are built against it) and OpenCV 4
# (OpenCV 5 renumbered the image type constants, which breaks Humble's cv_bridge).
RUN pip3 install --no-cache-dir "ultralytics<8.4" filterpy casadi onnxruntime pytest && \
    pip3 install --no-cache-dir --no-deps rtmlib && \
    pip3 install --no-cache-dir --force-reinstall --no-deps numpy==1.26.4 opencv-python==4.10.0.84

# Foxglove bridge (after the big pip layers so adding it didn't invalidate them)
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

# Cache the RTMPose weights in the image so the lab test doesn't depend on Wi-Fi
ENV TORCH_HOME=/opt/torch YOLO_CONFIG_DIR=/tmp
RUN python3 -c "from mmengine.runner import CheckpointLoader; CheckpointLoader.load_checkpoint('https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/rtmpose-s_simcc-body7_pt-body7_420e-256x192-acd4a1ef_20230504.pth', map_location='cpu')" && \
    chmod -R a+rX /opt/torch

WORKDIR /ws
