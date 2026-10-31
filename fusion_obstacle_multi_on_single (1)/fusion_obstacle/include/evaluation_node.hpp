#ifndef EVALUATION_NODE_HPP_
#define EVALUATION_NODE_HPP_

/******************************************************************************
 * EvaluationNode — نود ارزیابی (ROI + تشخیص/FP، تک‌هدف و چندهدف)
 *
 *  هدف ۰ = distance_m + expected_angle_deg ؛ اهداف اضافه = extra_target_angles_deg /
 *  extra_target_distances_m. مدل حرکت: p_i(t) = p0_i − s(t)·h (h = جهت حرکت ربات،
 *  پیش‌فرض هم‌جهت هدف ۰؛ approach_heading_deg برای تعیین صریح).
 *  هر کاندید (CUBE داخل ROI) حداکثر به یک هدف match می‌شود؛ کاندید بدون هدف = FP.
 *
 *  این هدر با evaluation_node.cpp نسخهٔ چندهدفی هم‌خوان است
 *  (approach_accel، roi_exclude_box، فریم‌های گمشده، e2e/pipeline latency، ...).
 ******************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <cstdint>
#include <deque>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

#include "metrics.hpp"

// پیام همراه با زمان wall-clock رسیدن (برای latency و پشتیبانی از --loop)
template <typename T>
struct Timed {
    T msg;
    double arrival_sec = 0.0;   // steady_clock هنگام دریافت
};

// یک هدف مورد انتظار در صحنه (جسم واقعی که باید دیده شود)
struct ExpectedTarget {
    double angle_deg = 0.0;      // سمت هدف [deg] (۰ = محور x جلو)
    double d0_m      = -1.0;     // فاصلهٔ اولیه/نامینال [m] (−1 = نامشخص)
};

class EvaluationNode : public rclcpp::Node
{
public:
    EvaluationNode();
    ~EvaluationNode() override = default;

    // پس از توقف rclcpp::spin صدا زده می‌شود تا summary و جدول نتایج نوشته شود
    void writeSummaryAndClose();

private:
    struct InputArrival {
        std::uint64_t id = 0;
        rclcpp::Time stamp;
        sensor_msgs::msg::PointCloud2 msg;
        double arrival_sec = 0.0;
    };

    // ── callback ها ────────────────────────────────────────────────────────
    void inputCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void groundCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void obstacleCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void markersCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg);
    void segRuntimeCallback(const std_msgs::msg::Float64::SharedPtr msg);
    void pipelineRuntimeCallback(const std_msgs::msg::Float64::SharedPtr msg);

    // ── همگام‌سازی پیام‌ها با stamp مشترک ─────────────────────────────────
    void tryProcessFrame();
    template <typename MsgT>
    const Timed<MsgT>* findByStamp(const std::map<rclcpp::Time, Timed<MsgT>>& buf,
                                   const rclcpp::Time& stamp, double tol) const;

    // ── اجرای ارزیابی روی یک فریم همگام ────────────────────────────────────
    void processFrame(const InputArrival& arrival,
                      const Timed<sensor_msgs::msg::PointCloud2>* ground,
                      const Timed<sensor_msgs::msg::PointCloud2>* obstacle,
                      const Timed<visualization_msgs::msg::MarkerArray>* markers);

    // ── مدل هدف / فریم‌های گمشده ───────────────────────────────────────────
    double motionStartSec(double fallback_stamp) const;
    // موقعیت مورد انتظار هدف i در base_link؛ خروجی = قابل‌ارزیابی بودن
    bool   expectedPosAt(size_t i, double t_sec, double& x, double& y) const;
    double expectedDistanceAt(size_t i, double t_sec) const;
    bool   anyTargetEvaluableAt(double t_sec) const;
    void   accountMissedFrames(double stamp_sec);

    // ── ابزارهای ROI ───────────────────────────────────────────────────────
    static bool markerInRoi(double x, double y, double z,
                            double min_r, double max_r,
                            double min_ang_deg, double max_ang_deg,
                            double min_z, double max_z);
    static double pointRange(double x, double y);
    static double pointAngleDeg(double x, double y);
    // جعبهٔ حذف [xmin,xmax,ymin,ymax,zmin,zmax]؛ خالی = هیچ نقطه‌ای حذف نمی‌شود
    bool inExcludeBox(double x, double y, double z) const {
        if (roi_exclude_box_.size() != 6) return false;
        const auto& b = roi_exclude_box_;
        return x >= b[0] && x <= b[1] && y >= b[2] && y <= b[3] && z >= b[4] && z <= b[5];
    }

    // ── خروجی ──────────────────────────────────────────────────────────────
    void openCsvFiles();
    void printRoiConfig() const;

    // ── پارامترها ──────────────────────────────────────────────────────────
    std::string algorithm_;   // نام الگوریتم (gem/gpf/csf) — فقط برای جدول نتایج
    std::string experiment_id_;
    std::string output_dir_;
    std::string input_topic_;
    std::string ground_topic_;
    std::string obstacle_topic_;
    std::string markers_topic_;
    double sync_tol_;        // [s]
    double distance_m_;      // فاصلهٔ اولیهٔ هدف ۰ [m] (−1 = نامشخص)
    double approach_speed_;  // [m/s] سرعت ربات (0 = ثابت)
    double approach_accel_ = 0.0;        // [m/s^2] شتاب ذوزنقه‌ای (0 = پرش آنی)
    double min_evaluable_forward_m_ = 0.1;  // [m] حداقل فاصلهٔ جلوی ربات برای evaluable بودن هدف
    double approach_heading_deg_ = -999.0;  // جهت حرکت ربات [deg]؛ −999 = هم‌جهت هدف ۰
    double motion_start_time_ = -1.0;    // [s] زمان شروع حرکت در دامنهٔ stamp (<0 = اولین فریم)
    bool   use_x_distance_ = false;
    double frame_period_s_ = 0.10;       // دورهٔ نامی فریم برای تشخیص فریم گمشده
    bool   dump_target_cloud_ = false;
    double dump_window_m_ = 1.5;
    double roi_max_abs_y_ = -1.0;        // ≤0 = خاموش
    std::vector<double> roi_exclude_box_;
    std::string sensor_;
    std::string scenario_;

    // ── ROI (پروتکل §۱) ────────────────────────────────────────────────────
    double roi_min_range_ = 0.30;
    double roi_max_range_ = 12.0;
    double roi_min_angle_deg_ = -180.0;
    double roi_max_angle_deg_ =  180.0;
    double roi_min_z_ = -0.50;
    double roi_max_z_ =  2.00;

    // ── معیار تطبیق (پروتکل §۲) ────────────────────────────────────────────
    double match_tolerance_m_ = 0.50;
    double match_max_dz_m_    = 0.60;
    double expected_target_z_m_ = 0.30;
    double expected_stop_distance_m_ = -1.0;
    int    confirmation_frames_ = 2;
    bool   debug_match_ = false;
    bool   include_coasted_ = false;
    double expected_angle_deg_ = 0.0;
    std::vector<double> extra_target_angles_deg_;
    std::vector<double> extra_target_distances_m_;

    // ── وضعیت سناریوی approach ─────────────────────────────────────────────
    double first_input_stamp_sec_ = -1.0;
    bool   has_first_det_ = false;
    double first_det_range_ = std::numeric_limits<double>::quiet_NaN();
    double min_det_range_   = std::numeric_limits<double>::infinity();

    // ── بافر پیام‌ها ───────────────────────────────────────────────────────
    std::vector<InputArrival> input_arrivals_;
    std::map<rclcpp::Time, Timed<sensor_msgs::msg::PointCloud2>> ground_buf_;
    std::map<rclcpp::Time, Timed<sensor_msgs::msg::PointCloud2>> obstacle_buf_;
    std::map<rclcpp::Time, Timed<visualization_msgs::msg::MarkerArray>> markers_buf_;
    std::unordered_set<std::uint64_t> processed_ids_;
    std::uint64_t next_arrival_id_ = 1;

    // ── وضعیت تطبیق هدف-به-کاندید (تأیید زمانی) ─────────────────────────────
    std::vector<std::deque<bool>> target_match_windows_;
    std::vector<ExpectedTarget> targets_;

    // ── شمارنده‌های هر هدف (چندهدفی) ───────────────────────────────────────
    std::vector<long> tgt_eval_;          // فریم‌های پردازش‌شدهٔ قابل‌ارزیابی
    std::vector<long> tgt_det_;           // از آن‌ها confirmed
    std::vector<long> tgt_missed_eval_;   // فریم‌های گمشدهٔ قابل‌ارزیابی (شکست)

    // ── داده‌های جمع‌شده برای summary ─────────────────────────────────────
    std::vector<double> latency_ms_vec_;
    std::vector<double> e2e_latency_ms_vec_;   // fused_cloud → markers
    std::vector<double> seg_rt_ms_vec_;
    std::vector<double> pipeline_ms_vec_;      // کل چرخهٔ نود فیوژن
    std::vector<int>    det_count_vec_;
    std::vector<double> det_range_vec_;
    std::vector<double> range_err_vec_;
    std::vector<long>   n_input_vec_;
    std::vector<long>   n_ground_vec_;
    std::vector<long>   n_obstacle_vec_;
    long frame_count_   = 0;
    long latency_invalid_n_ = 0;
    long e2e_invalid_n_ = 0;

    // ── فریم‌های گمشده / سلامت پخش bag ─────────────────────────────────────
    double last_input_stamp_sec_ = -1.0;
    double last_stamp_sec_ = -1.0;
    long   bag_restarts_ = 0;
    long   frames_missed_total_ = 0;
    long   frames_missed_evaluable_ = 0;
    long   gap_discontinuities_ = 0;
    bool   time_domain_mismatch_ = false;

    // ── تشخیص علامت محور x ─────────────────────────────────────────────────
    double matched_x_sum_ = 0.0;
    long   matched_x_n_ = 0;
    long   mirrored_x_hits_ = 0;

    // ── معیارهای ROI/تشخیص/FP (پروتکل §۲-§۴) ────────────────────────────────
    long frames_evaluable_ = 0;
    long frames_detected_  = 0;
    long frames_with_fp_   = 0;
    long total_matched_    = 0;
    long total_fp_markers_ = 0;
    std::vector<long>   n_in_roi_vec_;
    std::vector<long>   raw_fp_points_vec_;
    std::vector<double> det_rate_per_frame_;
    std::vector<int>    fp_count_per_frame_;

    // ── فایل‌ها ────────────────────────────────────────────────────────────
    std::ofstream f_frames_, f_timing_, f_summary_;
    std::string exp_dir_;
    bool files_open_ = false;
    bool table_header_written_ = false;

    // ── Subscriber ها ──────────────────────────────────────────────────────
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_input_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_ground_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_obstacle_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr sub_markers_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_seg_rt_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_pipeline_rt_;
};

#endif // EVALUATION_NODE_HPP_
