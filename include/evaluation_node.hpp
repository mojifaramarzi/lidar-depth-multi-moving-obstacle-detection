#ifndef EVALUATION_NODE_HPP_
#define EVALUATION_NODE_HPP_

/******************************************************************************
 * EvaluationNode — نود ارزیابی (نسخه بدون Ground Truth)
 *
 *  ■ سناریوی چند جسم (multi-object):
 *    پارامتر distances_m لیست فاصله‌های اولیه/اسمی اجسام است، مثلاً:
 *        distances_m: [1.0, 1.0, 2.5]
 *    برای هر فریم و برای «هر جسم»:
 *      - APPROACH: expected_i(t) = d0_i − approach_speed·(t − t0)
 *      - STATIC  : expected_i = d0_i
 *      - نزدیک‌ترین مارکر تشخیص به expected_i انتخاب و خطای آن گزارش می‌شود
 *    اجسادی که expected آنها < 0.1m شده (ربات به آنها رسیده/عبور کرده)
 *    از ارزیابی فاصله کنار گذاشته می‌شوند.
 *
 *  ■ سازگاری با عقب:
 *    اگر distances_m خالی باشد و distance_m مقدار معتبر داشته باشد،
 *    رفتار دقیقاً نسخهٔ تک‌جسم قبلی است.
 *
 * خروجی‌ها در:  output_dir/<experiment_id>/
 *   frames.csv  (ستون‌های exp_i / det_i / err_i به ازای هر جسم)
 *   timing.csv  summary.txt   +  results_table.csv
 ******************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <cstdint>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

#include "metrics.hpp"

template <typename T>
struct Timed {
    T msg;
    double arrival_sec = 0.0;
};

class EvaluationNode : public rclcpp::Node
{
public:
    EvaluationNode();
    ~EvaluationNode() override = default;

    void writeSummaryAndClose();

private:
    struct InputArrival {
        std::uint64_t id = 0;
        rclcpp::Time stamp;
        sensor_msgs::msg::PointCloud2 msg;
        double arrival_sec = 0.0;
    };

    void inputCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void groundCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void obstacleCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void markersCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg);
    void segRuntimeCallback(const std_msgs::msg::Float64::SharedPtr msg);

    void tryProcessFrame();
    template <typename MsgT>
    const Timed<MsgT>* findByStamp(const std::map<rclcpp::Time, Timed<MsgT>>& buf,
                                   const rclcpp::Time& stamp, double tol) const;

    void processFrame(const InputArrival& arrival,
                      const Timed<sensor_msgs::msg::PointCloud2>* ground,
                      const Timed<sensor_msgs::msg::PointCloud2>* obstacle,
                      const Timed<visualization_msgs::msg::MarkerArray>* markers);

    void openCsvFiles();

    // ── پارامترها ──────────────────────────────────────────────────────
    std::string algorithm_;
    std::string experiment_id_;
    std::string output_dir_;
    std::string input_topic_;
    std::string ground_topic_;
    std::string obstacle_topic_;
    std::string markers_topic_;
    double sync_tol_;

    // ■ multi-object: لیست فاصله‌ها [m]
    //   APPROACH: فاصلهٔ اولیهٔ هر جسم در لحظهٔ شروع حرکت
    //   STATIC  : فاصلهٔ اسمی ثابت هر جسم
    std::vector<double> distances_m_;
    // (سازگاری عقب) فاصلهٔ تک‌جسم قبلی؛ −1 = نامشخص/استفاده نشده
    double distance_m_ = -1.0;

    double approach_speed_;
    double motion_start_time_ = -1.0;
    bool   use_x_distance_ = false;
    std::string sensor_;
    std::string scenario_;

    // ── وضعیت سناریو ─────────────────────────────────────────────────────
    double first_input_stamp_sec_ = -1.0;
    bool   has_first_det_ = false;
    double first_det_range_ = std::numeric_limits<double>::quiet_NaN();
    double min_det_range_   = std::numeric_limits<double>::infinity();

    // ■ آمار «به‌ازای هر جسم»
    std::vector<std::vector<double>> det_range_per_obj_;
    std::vector<std::vector<double>> range_err_per_obj_;
    std::vector<char>    has_first_det_per_obj_;
    std::vector<double>  first_det_range_per_obj_;
    std::vector<double>  min_det_range_per_obj_;
    std::vector<long>    frames_with_det_per_obj_;

    // ── بافر پیام‌ها ───────────────────────────────────────────────────────
    std::vector<InputArrival> input_arrivals_;
    std::map<rclcpp::Time, Timed<sensor_msgs::msg::PointCloud2>> ground_buf_;
    std::map<rclcpp::Time, Timed<sensor_msgs::msg::PointCloud2>> obstacle_buf_;
    std::map<rclcpp::Time, Timed<visualization_msgs::msg::MarkerArray>> markers_buf_;
    std::unordered_set<std::uint64_t> processed_ids_;
    std::uint64_t next_arrival_id_ = 1;

    // ── داده‌های جمع‌شده (ادغام‌شده روی همهٔ اجسام) ──────────────────────
    std::vector<double> latency_ms_vec_;
    std::vector<double> seg_rt_ms_vec_;
    std::vector<int>    det_count_vec_;
    std::vector<double> det_range_vec_;   // همهٔ فواصل تشخیص منتخب (ادغام)
    std::vector<double> range_err_vec_;   // همهٔ خطاها (ادغام)
    std::vector<long>   n_input_vec_;
    std::vector<long>   n_ground_vec_;
    std::vector<long>   n_obstacle_vec_;
    long frame_count_   = 0;
    long latency_invalid_n_ = 0;

    // ── فایل‌ها ────────────────────────────────────────────────────────────
    std::ofstream f_frames_, f_timing_, f_summary_;
    std::string exp_dir_;
    bool files_open_ = false;
    bool table_header_written_ = false;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_input_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_ground_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_obstacle_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr sub_markers_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_seg_rt_;
};

#endif // EVALUATION_NODE_HPP_
