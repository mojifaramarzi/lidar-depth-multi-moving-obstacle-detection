# fusion_obstacle — نسخهٔ نهایی (سناریوی سه جسم)

## ساختار
    fusion_obstacle/
    ├── CMakeLists.txt / package.xml
    ├── include/   ground_segmentation.hpp, ground_segmentation_fusion_ros.hpp,
    │              obstacle_detection.hpp, evaluation_node.hpp, metrics.hpp
    ├── src/       ground_segmentation.cpp, ground_segmentation_fusion_ros.cpp,
    │              obstacle_detection.cpp, evaluation_node.cpp
    ├── config/obstacle_detection_multi3.yaml
    ├── launch/  all_sensors_tf.launch_after.py, multi_object_experiment.launch.py
    └── scripts/stamp_arrival_republisher.py

## اصلاحات نسبت به نسخهٔ اولیه
1. evaluation: distances_m (چند جسم)، expected_i(t) برای هر جسم، آمار per-object
2. obstacle_detection: SELF_FILTER_RANGE 1.0 -> 0.6 (جسم ۱متری حذف نمی‌شود)
3. پارامتر جدید obs.enable_motion_filter (false در کانفیگ چندجسمه)
4. پاس‌ترو ۴ (fusion.use_passthrough4)
5. هشدار صریح در نود ارزیابی اگر motion_start_time اشتباه باشد

## اجرا
    cd ~/ros2_ws/src && cp -r fusion_obstacle_final fusion_obstacle
    cd ~/ros2_ws && colcon build --packages-select fusion_obstacle && source install/setup.bash
    ros2 bag play <bag> --clock
    ros2 launch fusion_obstacle multi_object_experiment.launch.py

## تنظیمات آزمایش (در لانچ)
    START_TIME     = -1.0 معادل: 'motion_start_time': -1.0   (یا زمان واقعی شروع حرکت)
    APPROACH_SPEED = 0.0 برای ربات ایستا (STATIC)
    DISTANCES_M    = [2.0, 2.0, 2.5]
