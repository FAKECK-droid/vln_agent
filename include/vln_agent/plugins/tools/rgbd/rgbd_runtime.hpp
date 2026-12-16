#pragma once

#include <array>
#include <condition_variable>
#include <functional>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rgbd_image_queue/srv/get_image.hpp>
#include <rgbd_image_queue/srv/get_image_batch.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include "vln_agent/plugins/tools/rgbd/utils.hpp"
#include "vln_agent/tools/tool_plugin_base.hpp"

namespace tf2_ros {class Buffer; class TransformListener;}

namespace vln_agent
{
class ToolCallbacks;
namespace rgbd {class Segmenter;}

/** @brief RGB-D 工具共享的取图客户端、标定、TF 和有界图像对缓存。 */
class RgbdRuntime : public SharedResource
{
public:
  /** @brief 创建专用回调线程；settings 来自 rgbd 工具组。 */
  RgbdRuntime(rclcpp::Node & node, const Json & settings);
  ~RgbdRuntime() override;

  /**
   * @brief 保存原始图像对及采样时变换，返回按比例缩放的彩色图。
   * @param arguments 取图模式和索引或年龄。
   * @param image_scale 返回彩色图的缩放因子，1.0 保持原尺寸。
   */
  ToolResult capture_pair(const Json & arguments, double image_scale);
  /** @brief 按两次取图的时间窗口选取图对并返回最新图，保留可查询的深度。 */
  ToolResult capture_pair_sequence(double image_scale, std::uint32_t limit);
  /** @brief 计算相机从当前朝向对准已缓存像素射线的水平转角，不读取深度图。 */
  ToolResult imageTurn(const Json & arguments, double & radians);
  /** @brief 只读取取图服务 STATUS，返回最新配对可用性与年龄，不传输图像。 */
  Json camera_state();
  /** @brief 使用实例掩码或正点深度，返回目标坐标系中的三维均值。 */
  ToolResult depth_project(const Json & arguments);
  /** @brief 采集一整轮，原图缓存与拼图映射一起发布，turn 在每张采图后执行。 */
  ToolResult capture_surround(const std::function<ToolResult(int)> & turn,
    double pause_sec, int tile_size, int gap_size, double yaw);
  /** @brief 将拼图提示还原至八张原图，再复用普通深度投影。 */
  ToolResult depth_project_surround(const Json & arguments);
  /** @brief 停止自身回调，释放未决请求、标定与图像缓存。 */
  void shutdown() noexcept override;

private:
  using GetImage = rgbd_image_queue::srv::GetImage;
  using GetImageBatch = rgbd_image_queue::srv::GetImageBatch;
  struct Calibration
  {
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info; ///< 固定的 K/D、尺寸和畸变模型。
    std::once_flag rays_once;  ///< 仅在首次掩码投影时构建原始像素射线表。
    cv::Mat rays;              ///< CV_64FC2 去畸变射线，同一标定的各 pair 共享。
  };
  struct Pair
  {
    std::string id;                         ///< 本资源内的图像对 ID，与服务端 pair_id 分开。
    std::uint64_t number{0};                 ///< ID 的数值部分，用于合并有效区间。
    GetImage::Response::ConstSharedPtr images;  ///< 同一响应中的彩色、深度压缩图及采样信息。
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;  ///< 捕获时使用的彩色相机标定。
    geometry_msgs::msg::TransformStamped fixed_from_camera;  ///< 深度采样时光学系到固定系的变换。
    std::shared_ptr<Calibration> calibration; ///< 同一标定共享射线表。
    cv::Mat color;                         ///< 原始 BGR；序列帧按需重新解码供 SAM 使用。
    cv::Size image_size;                   ///< 模型收到的彩色图实际像素尺寸。
    std::once_flag decode_once;             ///< 同一对深度只解码一次，允许并发查询。
    rgbd::DepthImage depth;                 ///< 首次查询后才占用解码后的像素内存。

    /** @brief 将无效深度标灰。传入空图时仅在需要混色时生成原尺寸预览。 */
    bool applyPreviewMask(cv::Mat & preview) const;
  };

  struct Surround
  {
    std::string id;
    std::array<std::shared_ptr<Pair>, 8> pairs;
    std::array<cv::Rect, 8> image_rects;  ///< 拼图中实际图像区域，不含留黑、中心格和间隔。
  };
  ToolResult capturePair(const Json & arguments, std::shared_ptr<Pair> & pair);
  /** @brief 检查标定与图像对齐，固化深度采样时的相机位姿。 */
  ToolResult preparePair(
    GetImage::Response::ConstSharedPtr response, std::shared_ptr<Pair> & pair, double tf_wait_sec);
  /** @brief 生成仅供显示的深度无效区遮罩，并追加预览及元数据。 */
  void appendCaptureImage(ToolResult & result, Pair & pair, double image_scale, const char * detail);
  /** @brief 持有 mutex_ 时合并普通深度缓存中的有效 ID 区间。 */
  Json validPairRangesLocked() const;
  ToolResult projectDepth(const std::shared_ptr<Pair> & pair, const Json & arguments);

  rclcpp::Node & node_;                     ///< 生命周期由宿主节点管理。
  std::unique_ptr<ToolCallbacks> callbacks_;  ///< 同组插件共用的独占回调组与线程。
  rclcpp::Client<GetImage>::SharedPtr client_;  ///< 不通过 Session 或其他组件取图。
  rclcpp::Client<GetImageBatch>::SharedPtr batch_client_;
  std::mutex batch_mutex_;                  ///< 同一取图窗口的读取和推进串行化。
  std::string batch_stream_id_;
  std::uint64_t batch_after_seq_{0};
  std::int64_t batch_after_steady_ns_{0};
  std::uint64_t batch_latest_id_{0};
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;  ///< 仅保留最新标定。
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;  ///< 按采样时间查询相机位姿的有界 TF 缓存。
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;  ///< 复用资源回调线程，不另起线程。
  std::string fixed_frame_;                 ///< 默认 map，固化采样时相机位姿。
  double timeout_sec_{2.0};                 ///< 服务与 TF 等待的时限。
  std::size_t max_pairs_{8};                ///< 仅保留仍可查询的最近 N 对，超出后 FIFO 淘汰。
  bool real_stamps_{true};                  ///< 仿真采样时间不转成 UTC。
  std::mutex mutex_;                       ///< 保护关闭状态、最新标定和缓存索引。
  bool closed_{false};                     ///< 关闭后不再向缓存写入图像。
  std::uint64_t next_id_{0};                ///< 只保存计数，不保存调用历史。
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;  ///< 最新标定；捕获时保存只读引用。
  std::shared_ptr<Calibration> calibration_; ///< 最新标定缓存，旧标定随其 pair 释放。
  std::mutex segmentation_mutex_;           ///< 序列化单个 TensorRT context 及其图像特征。
  std::unique_ptr<rgbd::Segmenter> segmenter_; ///< 按组配置预热或惰性加载的分割模型。
  std::condition_variable condition_;     ///< 关闭时打断环视停顿。
  std::shared_ptr<Surround> surround_;     ///< 最近一轮八对原图，不受普通取图 FIFO 淘汰。
  std::uint64_t next_surround_id_{0};
  std::deque<std::shared_ptr<Pair>> pairs_;  ///< 不保存工具输出 JSON/Base64。
};
}  // namespace vln_agent
