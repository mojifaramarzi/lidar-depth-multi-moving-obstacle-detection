#include "evaluation_node.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <sstream>

static constexpr double kBufferKeepSec = 5.0;

static double nowWallSec()
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

EvaluationNode::EvaluationNode()
    : Node("evaluation_node")
{
    // ── پارامترها ──────────────────────────────────────────────────────────
    declare_parameter("algorithm",    std::string(""));
    declare_parameter("experiment_id", std::string("EXP_UNKNOWN"));
    declare_parameter("output_dir",    std::string("~/experiment_results"));
    declare_parameter("input_topic",    std::string("/fused_cloud"));
    declare_parameter("ground_topic",   std::string("/ground_cloud"));
    declare_parameter("obstacle_topic", std::string("/obstacle_cloud"));
    declare_parameter("markers_topic",  std::string("/obstacle_markers"));
    declare_parameter("sync_tolerance", 0.05);
    declare_parameter("distance_m", -1.0);            // ← تک‌جسم (legacy)
    declare_parameter("distances_m", std::vector<double>{});  // ← چندجسم
    declare_parameter("approach_speed", 0.0);
    declare_parameter("motion_start_time", -1.0);
    declare_parameter("sensor", std::string(""));
    declare_parameter("scenario", std::string(""));
    declare_parameter("seg_runtime_topic", std::string("/seg_runtime_ms"));
    declare_parameter("use_x_distance", false);

    get_parameter("algorithm",     algorithm_);
    get_parameter("experiment_id", experiment_id_);
    get_parameter("output_dir",    output_dir_);
    get_parameter("input_topic",    input_topic_);
    get_parameter("ground_topic",   ground_topic_);
    get_parameter("obstacle_topic", obstacle_topic_);
    get_parameter("markers_topic",  markers_topic_);
    get_parameter("sync_tolerance", sync_tol_);
    get_parameter("distance_m", distance_m_);
    get_parameter("distances_m", distances_m_);
    get_parameter("approach_speed", approach_speed_);
    get_parameter("motion_start_time", motion_start_time_);
    get_parameter("sensor", sensor_);
    get_parameter("scenario", scenario_);
    std::string seg_rt_topic;
    get_parameter("seg_runtime_topic", seg_rt_topic);
    get_parameter("use_x_distance", use_x_distance_);

    // ■ سازگاری عقب: distances_m خالی → از distance_m تک‌جسم استفاده کن
    if (distances_m_.empty() && distance_m_ != -1.0)
        distances_m_.push_back(distance_m_);
    if (!distances_m_.empty()) distance_m_ = -1.0;  // از این به بعد لیست معتبر است

    // ■ آماده‌سازی آمار به‌ازای هر جسم
    const size_t N = distances_m_.size();
    det_range_per_obj_.resize(N);
    range_err_per_obj_.resize(N);
    has_first_det_per_obj_.assign(N, 0);
    first_det_range_per_obj_.assign(N, std::numeric_limits<double>::quiet_NaN());
    min_det_range_per_obj_.assign(N, std::numeric_limits<double>::infinity());
    frames_with_det_per_obj_.assign(N, 0);

    auto expandTilde = [](std::string path) {
        if (!path.empty() && path[0] == '~') {
            const char* home = std::getenv("HOME");
            if (home) path = std::string(home) + path.substr(1);
        }
        return path;
    };
    output_dir_ = expandTilde(output_dir_);

    RCLCPP_INFO(get_logger(), "================================================");
    RCLCPP_INFO(get_logger(), "  Evaluation Node (no-GT, multi-object version)");
    RCLCPP_INFO(get_logger(), "  Experiment : %s", experiment_id_.c_str());
    if (approach_speed_ > 1e-6) {
        RCLCPP_INFO(get_logger(), "  Scenario   : APPROACH (robot speed = %.2f m/s)", approach_speed_);
        std::ostringstream ds;
        for (size_t i = 0; i < N; ++i) ds << std::fixed << std::setprecision(2)
                                          << distances_m_[i] << (i + 1 < N ? ", " : "");
        RCLCPP_INFO(get_logger(), "  Objects    : %zu | initial distances = [ %s ] m", N, ds.str().c_str());
        RCLCPP_INFO(get_logger(), "  expected_i(t) = d0_i - v*(t - t0)");
        if (motion_start_time_ >= 0.0)
            RCLCPP_INFO(get_logger(), "  Motion start: t0 = %.3f s (parameter)", motion_start_time_);
        else
            RCLCPP_WARN(get_logger(), "  motion_start_time not set: t0 = first input frame");
    } else {
        RCLCPP_INFO(get_logger(), "  Scenario   : STATIC");
        std::ostringstream ds;
        for (size_t i = 0; i < N; ++i) ds << std::fixed << std::setprecision(2)
                                          << distances_m_[i] << (i + 1 < N ? ", " : "");
        RCLCPP_INFO(get_logger(), "  Objects    : %zu | nominal distances = [ %s ] m", N, ds.str().c_str());
    }
    RCLCPP_INFO(get_logger(), "  Topics     : in=%s ground=%s obstacle=%s markers=%s",
        input_topic_.c_str(), ground_topic_.c_str(),
        obstacle_topic_.c_str(), markers_topic_.c_str());
    RCLCPP_INFO(get_logger(), "================================================");

    openCsvFiles();

    sub_input_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::QoS(50),
        std::bind(&EvaluationNode::inputCallback, this, std::placeholders::_1));
    sub_ground_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        ground_topic_, rclcpp::QoS(50),
        std::bind(&EvaluationNode::groundCallback, this, std::placeholders::_1));
    sub_obstacle_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        obstacle_topic_, rclcpp::QoS(50),
        std::bind(&EvaluationNode::obstacleCallback, this, std::placeholders::_1));
    sub_markers_ = create_subscription<visualization_msgs::msg::MarkerArray>(
        markers_topic_, rclcpp::QoS(50),
        std::bind(&EvaluationNode::markersCallback, this, std::placeholders::_1));
    sub_seg_rt_ = create_subscription<std_msgs::msg::Float64>(
        seg_rt_topic, rclcpp::QoS(100),
        std::bind(&EvaluationNode::segRuntimeCallback, this, std::placeholders::_1));
}

void EvaluationNode::openCsvFiles()
{
    exp_dir_ = output_dir_ + "/" + experiment_id_;
    std::filesystem::create_directories(exp_dir_);

    const std::string table_path = output_dir_ + "/results_table.csv";
    table_header_written_ = std::filesystem::exists(table_path);
    f_summary_.open(table_path, std::ios::app);

    const size_t N = distances_m_.size();
    f_frames_.open(exp_dir_ + "/frames.csv");
    f_frames_ << "stamp_sec,n_input,n_ground,n_obstacle,n_detections,latency_ms";
    for (size_t i = 0; i < N; ++i)
        f_frames_ << ",exp_" << i << ",det_" << i << ",err_" << i;
    f_frames_ << "\n";

    f_timing_.open(exp_dir_ + "/timing.csv");
    f_timing_ << "stamp_sec,pipeline_latency_ms\n";

    files_open_ = true;
    RCLCPP_INFO(get_logger(), "[EVAL] outputs in: %s", exp_dir_.c_str());
}

void EvaluationNode::inputCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    InputArrival a;
    a.id          = next_arrival_id_++;
    a.stamp       = rclcpp::Time(msg->header.stamp);
    a.msg         = *msg;
    a.arrival_sec = nowWallSec();
    input_arrivals_.push_back(std::move(a));
    tryProcessFrame();
}

void EvaluationNode::groundCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    Timed<sensor_msgs::msg::PointCloud2> t;
    t.msg         = *msg;
    t.arrival_sec = nowWallSec();
    ground_buf_[rclcpp::Time(msg->header.stamp)] = std::move(t);
    tryProcessFrame();
}

void EvaluationNode::obstacleCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    Timed<sensor_msgs::msg::PointCloud2> t;
    t.msg         = *msg;
    t.arrival_sec = nowWallSec();
    obstacle_buf_[rclcpp::Time(msg->header.stamp)] = std::move(t);
    tryProcessFrame();
}

void EvaluationNode::markersCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
{
    rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
    for (const auto& mk : msg->markers) {
        const rclcpp::Time t(mk.header.stamp);
        if (t > stamp) stamp = t;
    }
    if (stamp.nanoseconds() == 0) return;

    Timed<visualization_msgs::msg::MarkerArray> t;
    t.msg         = *msg;
    t.arrival_sec = nowWallSec();
    markers_buf_[stamp] = std::move(t);
    tryProcessFrame();
}

void EvaluationNode::segRuntimeCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
    if (std::isfinite(msg->data) && msg->data >= 0.0) seg_rt_ms_vec_.push_back(msg->data);
}

template <typename MsgT>
const Timed<MsgT>* EvaluationNode::findByStamp(
    const std::map<rclcpp::Time, Timed<MsgT>>& buf,
    const rclcpp::Time& stamp,
    double tol) const
{
    auto it = buf.find(stamp);
    if (it != buf.end()) return &it->second;

    auto ub = buf.lower_bound(stamp);
    const Timed<MsgT>* best = nullptr;
    double best_dt = tol;
    auto check = [&](typename std::map<rclcpp::Time, Timed<MsgT>>::const_iterator i) {
        if (i == buf.end()) return;
        const double dt = std::fabs((i->first - stamp).seconds());
        if (dt <= best_dt) { best_dt = dt; best = &i->second; }
    };
    check(ub);
    if (ub != buf.begin()) check(std::prev(ub));
    return best;
}

void EvaluationNode::tryProcessFrame()
{
    if (!files_open_ || input_arrivals_.empty()) return;

    const rclcpp::Time newest = input_arrivals_.back().stamp;
    const rclcpp::Time cutoff = newest - rclcpp::Duration::from_seconds(kBufferKeepSec);
    while (!ground_buf_.empty()   && ground_buf_.begin()->first   < cutoff) ground_buf_.erase(ground_buf_.begin());
    while (!obstacle_buf_.empty() && obstacle_buf_.begin()->first < cutoff) obstacle_buf_.erase(obstacle_buf_.begin());
    while (!markers_buf_.empty()  && markers_buf_.begin()->first  < cutoff) markers_buf_.erase(markers_buf_.begin());

    while (!input_arrivals_.empty() &&
           input_arrivals_.front().stamp < cutoff) {
        processed_ids_.erase(input_arrivals_.front().id);
        input_arrivals_.erase(input_arrivals_.begin());
    }

    for (const auto& arrival : input_arrivals_) {
        if (processed_ids_.count(arrival.id)) continue;

        const auto* g = findByStamp(ground_buf_,  arrival.stamp, sync_tol_);
        const auto* o = findByStamp(obstacle_buf_, arrival.stamp, sync_tol_);
        const auto* m = findByStamp(markers_buf_,  arrival.stamp, sync_tol_);

        if (!g) continue;
        if (!m) continue;   // صبر تا رسیدن مارکرها (مثل نسخه قبلی)

        processed_ids_.insert(arrival.id);
        processFrame(arrival, g, o, m);
    }
}

void EvaluationNode::processFrame(
    const InputArrival& arrival,
    const Timed<sensor_msgs::msg::PointCloud2>* ground,
    const Timed<sensor_msgs::msg::PointCloud2>* obstacle,
    const Timed<visualization_msgs::msg::MarkerArray>* markers)
{
    const rclcpp::Time stamp(arrival.msg.header.stamp);
    const double stamp_sec = stamp.seconds();

    pcl::PointCloud<eval::PointT>::Ptr input(new pcl::PointCloud<eval::PointT>);
    pcl::PointCloud<eval::PointT>::Ptr pred_ground(new pcl::PointCloud<eval::PointT>);
    pcl::PointCloud<eval::PointT>::Ptr pred_obstacle(new pcl::PointCloud<eval::PointT>);
    pcl::fromROSMsg(arrival.msg, *input);
    pcl::fromROSMsg(ground->msg, *pred_ground);
    if (obstacle) pcl::fromROSMsg(obstacle->msg, *pred_obstacle);

    int n_detections = 0;
    if (markers) {
        for (const auto& mk : markers->msg.markers) {
            if (mk.type != visualization_msgs::msg::Marker::CUBE ||
                mk.action != visualization_msgs::msg::Marker::ADD) continue;
            if (mk.ns.find("_ids")    != std::string::npos ||
                mk.ns.find("coasted") != std::string::npos) continue;
            n_detections++;
        }
    }

    // ── فاصلهٔ مورد انتظار «به‌ازای هر جسم» در این فریم ────────────────
    const size_t N = distances_m_.size();
    if (first_input_stamp_sec_ < 0.0) first_input_stamp_sec_ = stamp_sec;
    const double t0_motion = (motion_start_time_ >= 0.0)
                                 ? motion_start_time_ : first_input_stamp_sec_;

    std::vector<double> expected(N, std::numeric_limits<double>::quiet_NaN());
    std::vector<char>   eval_on(N, 0);
    const double elapsed = (approach_speed_ > 1e-6)
                               ? std::max(0.0, stamp_sec - t0_motion) : 0.0;
    for (size_t i = 0; i < N; ++i)
    {
        // مقدار raw (بدون کلیپ) نوشته می‌شود تا خطای t0 در CSV دیده شود
        expected[i] = (approach_speed_ > 1e-6)
                          ? distances_m_[i] - approach_speed_ * elapsed
                          : distances_m_[i];
        // جسمِ رسیده/عبورشده از ربات از ارزیابی فاصله خارج می‌شود
        eval_on[i] = (expected[i] >= 0.1);
    }

    // ■ هشدار صریح در فریم اول اگر expectedها غیرواقعی‌اند (t0 اشتباه)
    if (frame_count_ == 0 && !distances_m_.empty() && approach_speed_ > 1e-6)
    {
        bool all_zero = true;
        for (size_t i = 0; i < N; ++i)
            if (expected[i] > 0.5 * distances_m_[i]) all_zero = false;
        if (all_zero)
            RCLCPP_WARN(get_logger(),
                "[EVAL] ALL expected distances ~= 0 at first frame "
                "(t0=%.1f, frame=%.1f, elapsed=%.1fs). "
                "motion_start_time is WRONG -- set it to -1.0 or the real motion start!",
                t0_motion, stamp_sec, elapsed);
        else
            RCLCPP_INFO(get_logger(),
                "[EVAL] first-frame expected[0]=%.2f m (t0=%.1f)",
                expected[0], t0_motion);
    }

    // ── فواصل همهٔ مارکرهای تشخیص (coasted کنار گذاشته می‌شود) ──────────
    std::vector<double> det_ranges;
    if (n_detections > 0) {
        det_ranges.reserve(n_detections);
        for (const auto& mk : markers->msg.markers) {
            if (mk.type != visualization_msgs::msg::Marker::CUBE ||
                mk.action != visualization_msgs::msg::Marker::ADD) continue;
            if (mk.ns.find("_ids")    != std::string::npos ||
                mk.ns.find("coasted") != std::string::npos) continue;
            det_ranges.push_back(use_x_distance_
                ? static_cast<double>(mk.pose.position.x)
                : std::hypot(mk.pose.position.x, mk.pose.position.y));
        }
    }

    // ■ تطبیق هر جسم به نزدیک‌ترین تشخیص (اجسام با فاصلهٔ یکسان مثل
    //   دو جسم ۱متری ممکن است همان تشخیص را انتخاب کنند — قابل قبول است)
    std::vector<double> det(N, std::numeric_limits<double>::quiet_NaN());
    std::vector<double> err(N, std::numeric_limits<double>::quiet_NaN());
    for (size_t i = 0; i < N; ++i)
    {
        if (!eval_on[i] || det_ranges.empty()) continue;
        det[i] = *std::min_element(
            det_ranges.begin(), det_ranges.end(),
            [&](double a, double b) {
                return std::fabs(a - expected[i]) < std::fabs(b - expected[i]);
            });
        err[i] = std::fabs(det[i] - expected[i]);

        det_range_per_obj_[i].push_back(det[i]);
        range_err_per_obj_[i].push_back(err[i]);
        frames_with_det_per_obj_[i]++;
        if (!has_first_det_per_obj_[i]) {
            has_first_det_per_obj_[i] = 1;
            first_det_range_per_obj_[i] = det[i];
        }
        if (det[i] < min_det_range_per_obj_[i]) min_det_range_per_obj_[i] = det[i];

        det_range_vec_.push_back(det[i]);
        range_err_vec_.push_back(err[i]);
    }

    // اولین برداشت کلی (هر تشخیصی)
    if (!det_ranges.empty() && !has_first_det_) {
        has_first_det_ = true;
        first_det_range_ = *std::min_element(det_ranges.begin(), det_ranges.end());
    }
    if (!det_ranges.empty())
        for (double d : det_ranges)
            if (d < min_det_range_) min_det_range_ = d;

    frame_count_++;
    n_input_vec_.push_back(static_cast<long>(input->size()));
    n_ground_vec_.push_back(static_cast<long>(pred_ground->size()));
    n_obstacle_vec_.push_back(static_cast<long>(pred_obstacle->size()));
    det_count_vec_.push_back(n_detections);

    // ── CSV فریم‌ها ───────────────────────────────────────────────────────
    f_frames_ << std::fixed << std::setprecision(6)
              << stamp_sec << "," << input->size() << ","
              << pred_ground->size() << "," << pred_obstacle->size() << ","
              << n_detections;

    const double latency_ms = (ground->arrival_sec - arrival.arrival_sec) * 1000.0;
    if (latency_ms >= 0.0) latency_ms_vec_.push_back(latency_ms);
    else                   latency_invalid_n_++;

    f_frames_ << "," << std::setprecision(3) << latency_ms;
    for (size_t i = 0; i < N; ++i)
    {
        if (std::isfinite(expected[i])) f_frames_ << "," << std::setprecision(3) << expected[i];
        else                            f_frames_ << ",";
        if (std::isfinite(det[i]))      f_frames_ << "," << std::setprecision(3) << det[i];
        else                            f_frames_ << ",";
        if (std::isfinite(err[i]))      f_frames_ << "," << std::setprecision(3) << err[i];
        else                            f_frames_ << ",";
    }
    f_frames_ << "\n";
    f_frames_.flush();

    f_timing_ << std::fixed << std::setprecision(6)
              << stamp_sec << "," << std::setprecision(3) << latency_ms << "\n";
}

void EvaluationNode::writeSummaryAndClose()
{
    if (!files_open_) return;

    const eval::TimingSummary t   = eval::summarizeTimings(latency_ms_vec_);
    const eval::TimingSummary srt = eval::summarizeTimings(seg_rt_ms_vec_);
    const size_t N = distances_m_.size();

    auto meanLong = [](const std::vector<long>& v) -> double {
        if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
        double s = 0.0;
        for (long x : v) s += static_cast<double>(x);
        return s / v.size();
    };
    auto meanInt = [](const std::vector<int>& v) -> double {
        if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
        double s = 0.0;
        for (int x : v) s += static_cast<double>(x);
        return s / v.size();
    };

    std::ostringstream s;
    s << "experiment_id: " << experiment_id_ << "\n"
      << "algorithm: " << (algorithm_.empty() ? "-" : algorithm_) << "\n"
      << "frames: " << frame_count_ << "\n"
      << "\n[Frame statistics]\n"
      << std::fixed << std::setprecision(2)
      << "mean_input_points:    " << meanLong(n_input_vec_) << "\n"
      << "mean_ground_points:   " << meanLong(n_ground_vec_) << "\n"
      << "mean_obstacle_points: " << meanLong(n_obstacle_vec_) << "\n"
      << "mean_detections:      " << meanInt(det_count_vec_) << "\n";

    // ═══ ارزیابی فاصله — به‌ازای هر جسم ═══════════════════════════════
    s << "\n[Distance evaluation]\n";
    if (approach_speed_ > 1e-6) {
        s << "scenario:              APPROACH (moving robot)\n"
          << std::setprecision(3)
          << "approach_speed_mps:    " << approach_speed_ << "\n";
    } else {
        s << "scenario:              STATIC\n";
    }

    for (size_t i = 0; i < N; ++i)
    {
        s << "\n[Object " << i << "] d0 = "
          << std::fixed << std::setprecision(3) << distances_m_[i] << " m\n";
        if (approach_speed_ > 1e-6)
            s << "  expected(t) = d0 - v*(t - t0)\n";
        s << std::setprecision(3)
          << (use_x_distance_ ? "  mean_det_x_m:          " : "  mean_det_range_m:      ")
          << eval::meanOf(det_range_per_obj_[i]) << "\n"
          << "  first_det_range_m:     "
          << (has_first_det_per_obj_[i]
                  ? std::to_string(first_det_range_per_obj_[i]) : std::string("-")) << "\n"
          << "  closest_det_range_m:   "
          << (has_first_det_per_obj_[i]
                  ? std::to_string(min_det_range_per_obj_[i]) : std::string("-")) << "\n"
          << (use_x_distance_ ? "  mean_abs_x_err_m:      " : "  mean_abs_range_err_m:  ")
          << eval::meanOf(range_err_per_obj_[i]) << "\n"
          << "  frames_with_detection: " << frames_with_det_per_obj_[i]
          << " / " << frame_count_ << "\n";
    }

    s << "\n[All objects pooled]\n" << std::setprecision(3)
      << (use_x_distance_ ? "mean_det_x_m:          " : "mean_det_range_m:      ")
      << eval::meanOf(det_range_vec_) << "\n"
      << (use_x_distance_ ? "mean_abs_x_err_m:      " : "mean_abs_range_err_m:  ")
      << eval::meanOf(range_err_vec_) << "\n"
      << "first_detection_range_m:  "
      << (has_first_det_ ? std::to_string(first_det_range_) : std::string("-")) << "\n"
      << "closest_detection_range_m:"
      << (has_first_det_ ? std::to_string(min_det_range_) : std::string("-")) << "\n";

    s << "\n[Runtime / pipeline latency]\n"
      << std::setprecision(3)
      << "n:      " << t.n
      << "  (invalid: " << latency_invalid_n_ << ")\n"
      << "mean:   " << t.mean   << " ms\n"
      << "median: " << t.median << " ms\n"
      << "p95:    " << t.p95    << " ms\n"
      << "p99:    " << t.p99    << " ms\n"
      << "max:    " << t.max_v  << " ms\n"
      << "\n[Segmentation runtime]\n"
      << "n:      " << srt.n << "\n"
      << "mean:   " << srt.mean   << " ms\n"
      << "median: " << srt.median << " ms\n"
      << "p95:    " << srt.p95    << " ms\n"
      << "p99:    " << srt.p99    << " ms\n"
      << "max:    " << srt.max_v  << " ms\n";

    const std::string summary_path = exp_dir_ + "/summary.txt";
    std::ofstream summary_file(summary_path);
    summary_file << s.str();
    summary_file.close();

    // ── ردیف جامع نتایج ────────────────────────────────────────────────────
    if (f_summary_.is_open()) {
        if (!table_header_written_) {
            f_summary_ << "experiment_id,algorithm,sensor,scenario,distances_m,approach_speed_mps,frames,"
                          "mean_input_points,mean_ground_points,mean_obstacle_points,"
                          "mean_detections,mean_det_range_m,mean_abs_range_err_m,"
                          "first_det_range_m,min_det_range_m,"
                          "latency_mean_ms,latency_median_ms,latency_p95_ms,"
                          "latency_p99_ms,latency_max_ms,"
                          "seg_rt_mean_ms,seg_rt_median_ms,seg_rt_p95_ms,"
                          "seg_rt_p99_ms,seg_rt_max_ms\n";
            table_header_written_ = true;
        }
        std::ostringstream dss;
        for (size_t i = 0; i < N; ++i) dss << std::fixed << std::setprecision(2)
                                           << distances_m_[i] << (i + 1 < N ? ";" : "");
        f_summary_ << std::fixed << std::setprecision(4)
                   << experiment_id_ << "," << algorithm_ << ","
                   << sensor_ << "," << scenario_ << ","
                   << (N > 0 ? dss.str() : std::string("")) << ","
                   << approach_speed_ << ","
                   << frame_count_ << ","
                   << std::setprecision(2)
                   << meanLong(n_input_vec_) << ","
                   << meanLong(n_ground_vec_) << ","
                   << meanLong(n_obstacle_vec_) << ","
                   << meanInt(det_count_vec_) << ","
                   << eval::meanOf(det_range_vec_) << ","
                   << eval::meanOf(range_err_vec_) << ",";
        if (has_first_det_) {
            f_summary_ << std::setprecision(3)
                       << first_det_range_ << "," << min_det_range_;
        } else {
            f_summary_ << ",,";
        }
        if (std::isnan(t.mean)) f_summary_ << ",,,,,";
        else
            f_summary_ << "," << std::setprecision(3)
                       << t.mean << "," << t.median << "," << t.p95 << ","
                       << t.p99 << "," << t.max_v;
        if (std::isnan(srt.mean)) f_summary_ << ",,,,,\n";
        else
            f_summary_ << "," << srt.mean << "," << srt.median << ","
                       << srt.p95 << "," << srt.p99 << "," << srt.max_v << "\n";
        f_summary_.flush();
    }

    RCLCPP_INFO(get_logger(), "[EVAL] summary of %s:\n%s",
        experiment_id_.c_str(), s.str().c_str());
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<EvaluationNode>();
    rclcpp::spin(node);
    node->writeSummaryAndClose();
    rclcpp::shutdown();
    return 0;
}
