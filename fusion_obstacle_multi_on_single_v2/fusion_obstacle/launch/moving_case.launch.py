# moving_case.launch.py — جایگزین کپی/پیست دستورات ترمینال (moving_single_leo_asli.docx)
# همان پارامترهای دقیق هر آزمایش، در یک جا؛ فیوژن و ارزیابی هر دو از همین جدول می‌خوانند.
#
# ترتیب اجرا (هر کدام ترمینال جدا، یک بار):
#   1) ros2 launch fusion_obstacle all_sensors_tf.launch_after.py
#   2) python3 ~/ros2_ws/stamp_doctor.py /airy1/points /airy2/points /camera/camera/depth/color/points \
#          --ros-args -p use_sim_time:=true
#   3) killall -9 evaluation_node ground_segmentation_fusion_node 2>/dev/null
#      ros2 launch fusion_obstacle moving_case.launch.py case:=wood0 algorithm:=csf
#   4) (وقتی لاگ فیوژن «waiting»/آماده شد)  دستور bag که در لاگ چاپ می‌شود:
#      ros2 bag play <bag> --clock --topics /airy1/points /airy2/points /camera/camera/depth/color/points
#
# case ∈ wood0 | wood90 | abzar0 | abzar90 | danger      algorithm ∈ csf | gem | gpf
# sweep جسم کوتاه (مثلاً ۴ سانت): low_band:=0.10|0.05|0.03  min_h:=0.02  min_cluster:=3  voxel:=0.02  run_id:=lb003
#          (خالی = مقدار yaml؛ فقط وقتی داده شوند override می‌شوند)
# اختیاری: t0:=<stamp شروع حرکت> (اگر دامنهٔ زمانی bag با جدول نمی‌خواند؛ فیلتر و ارزیابی هر دو عوض می‌شوند)،
#          low_band:=0.10 (همان low_band_min برای هر سه الگوریتم؛ خالی = مقدار جدول هر case)،
#          coasted:=false (marker ترک‌های coasted شمرده نشود)،
#          exclude:=false (غیرفعال کردن جعبهٔ حذف ROI)،
#          dyn:=false (crop داینامیک خاموش؛ PassThrough x ثابت — برای اینکه ببینی هدف اصلاً در cloud هست)،
#          raw:=true (تاپیک‌های خام bag به‌جای /fix؛ stamp = header سنسور → t0 باید با --calibrate/اسکریپت حساب شود)،
#          hits:=2 (obs.min_track_hits: حداقل تعداد دیده‌شدن قبل از انتشار track)، age:=5 (obs.track_max_age)،
#          accel:=0.27 (پروفایل ذوزنقه‌ای در ارزیابی)، dump:=true (PCD اطراف هدف)

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = os.path.expanduser('~/ros2_ws/src/fusion_obstacle/config/obstacle_detection_moving.yaml')
BAG_DIR = os.path.expanduser('~/ros2_ws/')

# ── جدول آزمایش‌ها (مقادیر دقیقاً از docx) ──────────────────────────────
# flt_* = فیلتر داینامیک/PassThrough نود فیوژن، ev_* = ground-truth نود ارزیابی.
# ⚠ ev و flt عمداً جدا نگه داشته شده‌اند تا رفتار قبلی عوض نشود (بعضی مقادیرشان فرق دارد).
CASES = {
    'wood0': dict(
        bag='move_wood_box_250cm_0_deg',
        low_band={'csf': 0.10, 'gem': 0.10, 'gpf': 0.10},
        p2_max={'csf': -0.60, 'gem': -0.60, 'gpf': -0.60},
        flt=dict(speed=0.4, t0=1790342393.20, d0=2.7, stop=0.70, margin=0.3),
        y_gate=(-1.0, 1.10), mot_vmin_on=None,
        ev=dict(tag='wood0', scenario='approach_05mps', dist=2.88, speed=0.5,
                start=1790342393.20, stop=0.70, angle=180.0)),
    'wood90': dict(
        bag='move_wood_box_250cm_90_deg',
        low_band={'csf': 0.10, 'gem': 0.10, 'gpf': 0.10},
        p2_max={'csf': -0.60, 'gem': -0.60, 'gpf': -0.60},   # یکسان برای همهٔ الگوریتم‌ها
        flt=dict(speed=0.45, t0=1790342490.50, d0=2.6, stop=0.750, margin=0.3),
        y_gate=(-0.70, 0.70), mot_vmin_on=None,
        ev=dict(tag='wood90', scenario='approach_045mps', dist=2.91, speed=0.45,
                start=1790342490.50, stop=0.78, angle=170.4)),
    'abzar0': dict(
        bag='move_abzar_box_250cm_0_deg',
        low_band={'csf': 0.05, 'gem': 0.05, 'gpf': 0.05},
        p2_max={'csf': -0.60, 'gem': -0.60, 'gpf': -0.60},
        flt=dict(speed=0.45, t0=1790342603.25, d0=2.6, stop=0.41, margin=0.15),
        y_gate=(-0.70, 0.70), mot_vmin_on=0.10,
        ev=dict(tag='screw0', scenario='approach_046mps', dist=2.56, speed=0.46,
                start=1790342603.25, stop=0.41, angle=170.4)),
    'abzar90': dict(
        bag='move_abzar_box_250cm_90_deg',
        low_band={'csf': 0.04, 'gem': 0.05, 'gpf': 0.05},
        p2_max={'csf': -0.60, 'gem': -0.60, 'gpf': -0.60},
        flt=dict(speed=0.40, t0=1790342674.87, d0=2.93, stop=0.70, margin=0.15),
        y_gate=(-0.70, 0.70), mot_vmin_on=0.10,
        # ⚠ در docx دستور ارزیابی این case همان مقادیر abzar0 بود (start=603.25، dist=2.56،
        #   stop=0.41) که با bag این case (t≈674) نمی‌خواند. اینجا از مقادیر فیلتر گرفته شد:
        #   حتماً با اندازه‌گیری واقعی چک کنید.
        ev=dict(tag='screw90', scenario='approach_040mps', dist=2.93, speed=0.40,
                start=1790342674.87, stop=0.70, angle=170.4)),
    'danger': dict(
        bag='move_danger_250cm',
        low_band={'csf': 0.08, 'gem': 0.08, 'gpf': 0.08},
        p2_max={'csf': -0.60, 'gem': -0.60, 'gpf': -0.60},
        flt=dict(speed=0.5, t0=1790342208.0, d0=2.7, stop=0.9, margin=0.3),
        y_gate=(-1.0, 1.10), mot_vmin_on=None,
        # ⚠ در docx برای danger دستور ارزیابی نبود؛ از مقادیر فیلتر ساخته شد (زاویه 180 فرض).
        ev=dict(tag='danger', scenario='approach_05mps', dist=2.7, speed=0.5,
                start=1790342208.0, stop=0.9, angle=180.0)),
}

# ── قالب چندجسمی (کامنت‌شده — مقادیر را با اندازه‌گیری واقعی پر کن، حدس نزن) ─────────────
# ev['angle'], ev['dist'] = هدف ۰ = جسم مرجع روی محور حرکت (مدل توقف نسبت به همین جسم است).
# ev['extra'] = [(زاویهٔ دید [deg], فاصلهٔ اولیه [m]), ...] برای بقیهٔ اجسام، در فریم base_link،
#   همان قرارداد جهت x هدف ۰ (مثلاً جسم جلو = 180°؛ جسمی در -1.0 m جلو و +0.4 m چپ = (158.2, 1.077)).
# ev['heading'] = جهت حرکت ربات [deg] (جلو = 180). نگذاری = هم‌جهت هدف ۰.
# flt['d0'] = دورترین جسم؛ flt['stop'] و y_gate باید همهٔ اجسام را پوشش دهند (y_gate = [min y−1.0, max y+1.1]).
# هندسهٔ زیر از مارکرهای frames.csv (مرکز OBB) در EXP_MULTI3_CSF_001 درآمده، نه از فاصلهٔ اسمی جلوی جسم.
#   جعبهٔ آبی (هدف ۰): مرکز (-2.98, +0.34) → 173.6° / 3.00 m ؛ توقف مرکز ≈ -0.85 m
#   جسم ۱: (-1.36, -0.42) → -162.8° / 1.42 m ؛ جسم ۲: (-1.35, +0.95) → 144.9° / 1.65 m
# speed=0.4 از فیت مسیر جعبه آبی (خطا ۰٫۰۴۶ در برابر ۰٫۱۴۳ برای ۰٫۳) — با سرعت واقعی ثبت‌شده تأیید شود.
CASES['multi3'] = dict(
    bag='move_blue_box_250cm_wood_100cm_danger_100cm',
    low_band={'csf': 0.10, 'gem': 0.10, 'gpf': 0.10},
    p2_max={'csf': -0.60, 'gem': -0.60, 'gpf': -0.60},
    flt=dict(speed=0.3, t0=1790342919.6, d0=2.9, stop=0.9, margin=0.3),
    y_gate=(-1.0, 1.4), mot_vmin_on=None,
    ev=dict(tag='multi3', scenario='multi3_approach', dist=3.0, speed=0.3,
            start=1790342919.6, stop=0.85, angle=173.6, heading=180.0,
            extra=[(-162.8, 1.42), (144.9, 1.65)]))


def fusion_params(c, algo, dyn=True):
    f = c['flt']
    p = {
        'algorithm': algo,
        f'{algo}.low_band_min': c['low_band'][algo],
        'fusion.enable_lidar1': True, 'fusion.enable_lidar2': True, 'fusion.enable_depth': True,
        'lidar1_topic': ('' if c.get('raw') else '/fix') + '/airy1/points',
        'lidar2_topic': ('' if c.get('raw') else '/fix') + '/airy2/points',
        'depth_topic': ('' if c.get('raw') else '/fix') + '/camera/camera/depth/color/points',
        'use_sim_time': True,
        'fusion.use_passthrough': True,
        'fusion.passthrough_min': -0.5, 'fusion.passthrough_max': 0.5,
        'fusion.use_passthrough2': True,
        'fusion.passthrough2_max': c['p2_max'][algo],
        'fusion.passthrough2_dynamic': dyn,
        'fusion.passthrough2_dyn_speed': f['speed'],
        'fusion.passthrough2_dyn_t0': f['t0'],
        'fusion.passthrough2_dyn_d0': f['d0'],
        'fusion.passthrough2_dyn_stop': f['stop'],
        'fusion.passthrough2_dyn_margin': f['margin'],
        'fusion.use_passthrough3': True,
        'fusion.passthrough3_min': c['y_gate'][0], 'fusion.passthrough3_max': c['y_gate'][1],
        'obs.wall_rescue_min_remain': 150,
        'obs.track_max_age': 10,
    }
    if c['mot_vmin_on'] is not None:
        p['obs.mot_scene_vmin_on'] = c['mot_vmin_on']
    p.update(c.get('obs_over', {}))      # hits:= / age:= از خط فرمان
    return p


def cli_args(p):
    # پارامترهای launch (dict) از yaml پایین‌ترند: yaml با نام دقیق نود نوشته شده و برنده می‌شد
    # (مثلاً low_band_min و algorithm و obs.track_max_age نادیده گرفته می‌شد).
    # -p در خط فرمان بالاترین اولویت را دارد؛ رشته‌ها (x/y/z هم) با کوتیشن.
    def f(v):
        if isinstance(v, bool): return 'true' if v else 'false'
        if isinstance(v, str): return f"'{v}'"
        return repr(v)
    out = ['--ros-args']
    for k, v in p.items():
        out += ['-p', f'{k}:={f(v)}']
    return out


def eval_params(c, algo, accel, dump, exclude=True, coasted=True, run_id='001'):
    e = c['ev']
    p = {
        'use_sim_time': True,
        'algorithm': algo,
        'experiment_id': f"EXP_{e['tag']}_{algo.upper()}_{run_id}",
        'sensor': 'fusion_2lidar_1depth',
        'scenario': e['scenario'],
        'distance_m': e['dist'],
        'approach_speed': e['speed'],
        'approach_accel': accel,
        'motion_start_time': e['start'],
        'expected_stop_distance_m': e['stop'],
        'expected_angle_deg': e['angle'],
        'roi_min_range': 0.30, 'roi_max_range': 12.0,
        'roi_min_angle_deg': -180.0, 'roi_max_angle_deg': 180.0,
        'roi_min_z': -0.5, 'roi_max_z': 2.0,
        'match_tolerance_m': 0.5,
        'match_max_dz_m': 0.5,
        'expected_target_z_m': 0.2,
        'confirmation_frames': 2,
        'include_coasted': coasted,
        'dump_target_cloud': dump,
    }
    if e.get('extra'):          # اجسام اضافه (چندجسمی)
        p['extra_target_angles_deg'] = [float(a) for a, _ in e['extra']]
        p['extra_target_distances_m'] = [float(d) for _, d in e['extra']]
        p['min_evaluable_forward_m'] = 0.4   # مرکز مارکر نزدیک‌تر از ۰٫۴ m به ربات در نقطهٔ کور است
    if 'heading' in e:          # جهت حرکت ربات؛ نگذاری = هم‌جهت هدف ۰
        p['approach_heading_deg'] = float(e['heading'])
    if exclude:
        # marker ثابت (x≈p2_max−0.13، y≈0، z≈0.05) کنار لبهٔ crop (PassThrough x) از ربات/مصنوع لبه است
        # و در ROI ارزیابی نیست. y باریک (±0.05) تا هدفی که در انتها با y≈0.13 می‌ایستد حذف نشود.
        xm = c['p2_max'][algo]
        p['roi_exclude_box'] = [xm - 0.25, xm, -0.05, 0.05, -0.10, 0.15]
    return p


def _setup(context):
    case = LaunchConfiguration('case').perform(context)
    algo = LaunchConfiguration('algorithm').perform(context).lower()
    accel = float(LaunchConfiguration('accel').perform(context))
    dump = LaunchConfiguration('dump').perform(context).lower() == 'true'
    exclude = LaunchConfiguration('exclude').perform(context).lower() == 'true'
    coasted = LaunchConfiguration('coasted').perform(context).lower() == 'true'
    if case not in CASES:
        raise RuntimeError(f'case must be one of {list(CASES)}')
    if algo not in ('csf', 'gem', 'gpf'):
        raise RuntimeError('algorithm must be csf | gem | gpf')
    c = CASES[case]
    lb = LaunchConfiguration('low_band').perform(context).strip()
    if lb:   # override یکسان برای هر سه الگوریتم
        c = {**c, 'low_band': {k: float(lb) for k in ('csf', 'gem', 'gpf')}}
    run_id = LaunchConfiguration('run_id').perform(context).strip() or '001'
    dyn = LaunchConfiguration('dyn').perform(context).lower() == 'true'
    c = {**c, 'raw': LaunchConfiguration('raw').perform(context).lower() == 'true'}
    over = {}
    for arg, key, cast in (('hits', 'obs.min_track_hits', int), ('age', 'obs.track_max_age', int),
                           ('min_h', 'obs.min_obstacle_height', float),     # sweep اجسام کوتاه
                           ('min_cluster', 'obs.min_cluster_size', int),
                           ('voxel', 'lidar_voxel_leaf', float)):
        v = LaunchConfiguration(arg).perform(context).strip()
        if v: over[key] = cast(v)
    c = {**c, 'obs_over': over}
    t0 = LaunchConfiguration('t0').perform(context).strip()
    if t0:
        c = {**c, 'flt': {**c['flt'], 't0': float(t0)}, 'ev': {**c['ev'], 'start': float(t0)}}
    return [
        LogInfo(msg=f"[moving_case] {case}/{algo} — پس از آماده شدن فیوژن این را بزنید:\n"
                    f"  ros2 bag play {BAG_DIR}{c['bag']} --clock "
                    f"--topics /airy1/points /airy2/points /camera/camera/depth/color/points"),
        # نام فیلدها 'y' و 'x' و 'z' باید با کوتیشن YAML برسند؛ در فایل پارامتر launch مقدار y به bool
        # تبدیل می‌شد (خطای invalid type). همان شکل دستور ترمینال: -p "name:='y'"
        Node(package='fusion_obstacle', executable='ground_segmentation_fusion_node',
             # ترتیب مهم است: launch_ros آرگومان‌های کاربر را «قبل از» --params-file می‌گذارد و فایل بعدی برنده است؛
             # پس yaml را هم خودمان اول در arguments می‌دهیم و -p ها را بعد از آن.
             arguments=['--ros-args', '--params-file', CONFIG] + cli_args({
                 **fusion_params(c, algo, dyn),
                 'fusion.passthrough_field': 'z', 'fusion.passthrough2_field': 'x',
                 'fusion.passthrough3_field': 'y'})[1:],
             output='screen'),
        Node(package='fusion_obstacle', executable='evaluation_node',
             parameters=[eval_params(c, algo, accel, dump, exclude, coasted, run_id)], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('case', default_value='wood0'),
        DeclareLaunchArgument('algorithm', default_value='csf'),
        DeclareLaunchArgument('accel', default_value='0.0'),
        DeclareLaunchArgument('t0', default_value=''),
        DeclareLaunchArgument('low_band', default_value=''),
        DeclareLaunchArgument('run_id', default_value='001'),
        DeclareLaunchArgument('dyn', default_value='true'),
        DeclareLaunchArgument('raw', default_value='false'),
        DeclareLaunchArgument('hits', default_value=''),
        DeclareLaunchArgument('age', default_value=''),
        DeclareLaunchArgument('min_h', default_value=''),
        DeclareLaunchArgument('min_cluster', default_value=''),
        DeclareLaunchArgument('voxel', default_value=''),
        DeclareLaunchArgument('dump', default_value='false'),
        DeclareLaunchArgument('exclude', default_value='true'),
        DeclareLaunchArgument('coasted', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
