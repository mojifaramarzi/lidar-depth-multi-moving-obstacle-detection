# fusion_obstacle unified

هسته از `moving_single_leo` برداشته شده و منطق سناریوی `moving_multi` فقط به‌صورت legacy mode حفظ شده است.

## حالت‌ها
- single/approach: لانچ `moving_experiment.launch.py` با `distance_m`
- multi3 legacy: لانچ `multi_object_experiment.launch.py` با `distances_m`

## سازگاری اعمال‌شده
- `obs.enable_motion_filter` قدیمی multi در کنار `obs.motion_filter_enable` جدید پذیرفته می‌شود.
- اگر `distances_m` خالی باشد evaluation همان منطق moving_single/ROI است.
- اگر `distances_m` پر باشد evaluation به range-only matching قدیمی multi می‌رود و خروجی per-object برمی‌گرداند.

## build
colcon build --packages-select fusion_obstacle
