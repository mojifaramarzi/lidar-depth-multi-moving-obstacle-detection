# اجرای ۳ جسمی (CSF) — بر پایهٔ پکیج تک‌جسمی (low_band و pipeline_runtime موجود)

## ترمینال ۱ — stamp_doctor (مثل قبل)

## ترمینال ۲ — fusion
```bash
ALGO=csf; V=0.3; T0=1790342919.6
ros2 run fusion_obstacle ground_segmentation_fusion_node --ros-args \
  --params-file ~/ros2_ws/src/fusion_obstacle/config/obstacle_detection_moving.yaml \
  -p use_sim_time:=true -p algorithm:=$ALGO \
  -p lidar1_topic:=/fix/airy1/points -p lidar2_topic:=/fix/airy2/points \
  -p depth_topic:=/fix/camera/camera/depth/color/points -p depth_stamp_shift_ms:=0.0 \
  -p obs.motion_filter_enable:=false \
  -p fusion.use_passthrough:=true -p fusion.passthrough_field:=z -p fusion.passthrough_min:=-0.5 -p fusion.passthrough_max:=1.5 \
  -p fusion.use_passthrough2:=true -p fusion.passthrough2_field:=x -p fusion.passthrough2_min:=-3.0 -p fusion.passthrough2_max:=-0.60 \
  -p fusion.use_passthrough3:=true -p fusion.passthrough3_field:='"y"' -p fusion.passthrough3_min:=-1.0 -p fusion.passthrough3_max:=1.4 \
  -p fusion.passthrough2_dynamic:=true -p fusion.passthrough2_dyn_speed:=$V -p fusion.passthrough2_dyn_t0:=$T0 \
  -p fusion.passthrough2_dyn_d0:=2.9 -p fusion.passthrough2_dyn_stop:=0.9 -p fusion.passthrough2_dyn_margin:=0.3
```

## ترمینال ۳ — evaluation
```bash
ALGO=csf; V=0.3; T0=1790342919.6
ros2 run fusion_obstacle evaluation_node --ros-args \
  -p use_sim_time:=true -p experiment_id:=EXP_MULTI3_${ALGO^^}_002 -p algorithm:=$ALGO \
  -p sensor:=fusion_2lidar_1depth -p scenario:=multi3_approach \
  -p approach_speed:=$V -p motion_start_time:=$T0 -p approach_heading_deg:=180.0 \
  -p distance_m:=3.0 -p expected_angle_deg:=173.6 -p expected_stop_distance_m:=0.85 \
  -p extra_target_angles_deg:="[-162.8, 144.9]" -p extra_target_distances_m:="[1.42, 1.65]" \
  -p match_tolerance_m:=0.5 -p match_max_dz_m:=0.5 -p expected_target_z_m:=0.2 \
  -p confirmation_frames:=2 -p include_coasted:=true -p min_evaluable_forward_m:=0.4 \
  -p roi_exclude_box:="[-0.85, -0.6, -0.05, 0.05, -0.10, 0.15]"
```

## ترمینال ۴ — bag (replay خام برای پوشش ۱۰۰٪: بدون stamp_doctor و بدون /fix)
```bash
ros2 bag play ~/ros2_ws/move_blue_box_250cm_wood_100cm_danger_100cm --clock \
  --topics /airy1/points /airy2/points /camera/camera/depth/color/points
```
(با replay خام، در دستور fusion سه topic را به /airy1/points، /airy2/points و /camera/camera/depth/color/points برگردان.)

## یادداشت‌ها
- هندسه از مرکز مارکر OBB است، نه فاصلهٔ اسمی: جعبهٔ آبی 173.6°/3.00 m، جسم۱ −162.8°/1.42 m، جسم۲ 144.9°/1.65 m.
- GEM/GPF: فقط ALGO را عوض کن.
- ۴ جسمی: هندسه را بعد از اولین اجرا از marker0..5 در frames.csv دربیاور؛ سرعت و T0 را در fusion و eval یکی بگذار.
- با launch: `ros2 launch fusion_obstacle moving_case.launch.py case:=multi3 algorithm:=csf`

## sweep جسم کوتاه (جعبهٔ ۴ سانتی) — فقط این تست؛ جدول اصلی روی ۰٫۱۰ می‌ماند
هر مقدار یک اجرای جدا (launch + bag) با run_id متفاوت:
```bash
ros2 launch fusion_obstacle moving_case.launch.py case:=<case_screw> algorithm:=csf low_band:=0.10 run_id:=lb010   # مبنا
ros2 launch fusion_obstacle moving_case.launch.py case:=<case_screw> algorithm:=csf low_band:=0.05 min_h:=0.02 min_cluster:=3 voxel:=0.02 run_id:=lb005
ros2 launch fusion_obstacle moving_case.launch.py case:=<case_screw> algorithm:=csf low_band:=0.03 min_h:=0.02 min_cluster:=3 voxel:=0.02 run_id:=lb003
```
(`<case_screw>` را در CASES داخل launch بساز: bag، t0، فاصله و زاویهٔ جعبه را پر کن.)
