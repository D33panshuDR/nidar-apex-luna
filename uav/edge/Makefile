# Scout edge pipeline (nidar_pipeline) on the Jetson. Run from the repository root: make -C uav/edge <target>
SHELL := /bin/bash
export PATH := $(PATH):/usr/local/cuda/bin

# accuracy-first default engine; see `make -C uav/edge profiles`
ENGINE   ?= leaf-s-640x384
# seconds; 0 = until Ctrl-C
DURATION ?= 60
# usb (default): USB camera.  csi: the Raspberry Pi / CSI camera
CAM      ?= usb
USBDEV   ?= /dev/video0
ifeq ($(CAM),csi)
# Arducam AR0234 global-shutter camera on CSI: 1920x1200 @ 30 fps
CAMARGS   := --cam-width 1920 --cam-height 1200 --cam-fps 30 --cam-flip 0
CHECKARGS :=
else
CAMARGS   := --cam-device $(USBDEV) --cam-width 1280 --cam-height 720 --cam-fps 30
CHECKARGS := --device $(USBDEV) --width 1280 --height 720 --fps 30
endif
BUILD    := build
ENG_DIR  := models/engines
RUNS     := ../../runs/edge

.PHONY: help build test engine engines check check-camera check-pixhawk run record stop last status profiles

help:
	@echo "First time:   make -C uav/edge build engine     (engine build: ~15 min, run nothing else meanwhile)"
	@echo "Each flight:  make -C uav/edge check   then   uav/edge/run_scout.sh ...   (pipeline + rs_air)"
	@echo ""
	@echo "  build           compile nidar_pipeline, nidar_record, probes and tests"
	@echo "  test            run the unit tests (MAVLink parser, pose buffer, GPU kernels)"
	@echo "  engine          build the TensorRT engine ENGINE=<model>-<WxH> from models/<WxH>/<model>.onnx"
	@echo "  engines         build all four engines (about an hour)"
	@echo "  check           check camera and Pixhawk"
	@echo "  run             pipeline only, live, publishing to rs_air's port (ENGINE=, DURATION=)"
	@echo "  record          raw video + frame times + full-rate pose, no detector"
	@echo "  stop | last | status | profiles"
	@echo "  Camera: USB (USBDEV=$(USBDEV)) by default; CAM=csi for the CSI camera."
	@echo ""
	@echo "Current: ENGINE=$(ENGINE) DURATION=$(DURATION) CAM=$(CAM)"

build:
	mkdir -p $(BUILD) && cd $(BUILD) && cmake .. -DCMAKE_BUILD_TYPE=Release > /dev/null && \
	  $(MAKE) -j3 nidar_pipeline nidar_record camera_probe mavlink_probe test_mavlink test_pose_buffer test_kernels 2>&1 | grep -E "error|Built target"
	@test -x $(BUILD)/nidar_pipeline

test: build
	$(BUILD)/test_mavlink && $(BUILD)/test_pose_buffer && $(BUILD)/test_kernels | tail -1

# Engines are built on this device only (hardware/TensorRT-specific). Name = <model>-<WxH>.
engine:
	@m=$(ENGINE); model=$${m%-*}; size=$${m##*-}; onnx=models/$$size/$$model.onnx; \
	 [ -f $$onnx ] || { echo "missing $$onnx"; exit 1; }; mkdir -p $(ENG_DIR); \
	 if [ -f $(ENG_DIR)/$$m-fp16.engine ]; then echo "$(ENG_DIR)/$$m-fp16.engine already exists"; \
	 else ./build_trt_engine.sh $$onnx $(ENG_DIR)/$$m-fp16.engine fp16; fi

engines:
	for e in leaf-s-640x384 leaf-s-512x288 leaf-n-640x384 leaf-n-512x288; do $(MAKE) engine ENGINE=$$e || exit 1; done

check: check-camera check-pixhawk

check-camera:
	@mkdir -p $(RUNS)/snapshots
	$(BUILD)/camera_probe --frames 90 --out $(RUNS)/snapshots/check-camera.png $(CHECKARGS)

check-pixhawk:
	$(BUILD)/mavlink_probe --seconds 5

run:
	./run_live.sh $(DURATION) $(ENGINE) $(CAMARGS)

record:
	$(BUILD)/nidar_record --dir $(RUNS)/rec-$$(date +%Y%m%d-%H%M%S) --duration $(DURATION) $(CAMARGS)

stop:
	@pkill -INT -x nidar_pipeline && echo "stop signal sent" || echo "nothing running"

last:
	@d=$$(ls -dt $(RUNS)/live/run-* 2>/dev/null | head -1); [ -n "$$d" ] || { echo "no runs yet"; exit 0; }; \
	 echo "$$d"; python3 -c "import json; r=json.load(open('$$d/summary.json')); \
	 print('frames',r['frames_processed'],' fps %.1f'%r['fps_steady'],' latency p50 %.0f ms'%r['latency_ms']['capture_to_result']['p50'], \
	 ' geotag ok',r['geotag_local_ok_frames'],' dropped',r.get('dropped_by_queue'),' published',r.get('published'))"

status:
	@ls -1 $(ENG_DIR) 2>/dev/null | sed 's/^/engine: /'; \
	 timeout 2 tegrastats --interval 1000 2>/dev/null | head -1 | cut -c1-200; free -m | sed -n 2p

profiles:
	@echo "engine name        mAP@0.5   live fps   (Jetson Nano, 2 workers + graph)"
	@echo "leaf-s-640x384     0.487     11.4       default, accuracy first"
	@echo "leaf-s-512x288     0.432     17.8"
	@echo "leaf-n-640x384     0.370     20.9"
	@echo "leaf-n-512x288     0.323     30.0       camera limit"
