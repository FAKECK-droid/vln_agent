#include "vln_agent/plugins/tools/rgbd/segmentation.hpp"

#include <algorithm>
#include <stdexcept>
#ifdef VLN_AGENT_HAS_SEGMENT_TOOLS
#include <pluginlib/class_loader.hpp>
#include <segment_tools/tensorrt_segmenter.hpp>
#endif

namespace vln_agent::rgbd
{
void Segmenter::loadModel()
{
#ifdef VLN_AGENT_HAS_SEGMENT_TOOLS
  auto loader = std::make_shared<pluginlib::ClassLoader<segment_tools::TensorRtSegmenter>>(
    "segment_tools", "segment_tools::TensorRtSegmenter");
  auto model = loader->createSharedInstance(
    settings_.value("plugin", std::string("segment_tools/MobileSam")));
  segment_tools::SegmenterOptions options;
  options.engine_directory = settings_.at("engine_directory").get<std::string>();
  options.encoder_precision = settings_.value("encoder_precision", options.encoder_precision);
  options.decoder_precision = settings_.value("decoder_precision", options.decoder_precision);
  options.cuda_graph = settings_.value("cuda_graph", options.cuda_graph);
  options.min_score = settings_.value("min_score", options.min_score);
  model->configure(options);
  loader_ = std::move(loader);
  model_ = std::move(model);
#else
  throw std::runtime_error("当前构建未链接 segment_tools");
#endif
}

Segmenter::Segmenter(Json settings) : settings_(std::move(settings))
{
#ifdef VLN_AGENT_HAS_SEGMENT_TOOLS
  if (settings_.value("warmup_on_initialize", false)) {
    loadModel();
    model_->warmup();
  }
#endif
}
Segmenter::~Segmenter() = default;

void Segmenter::setImage(const std::string & pair_id, const cv::Mat & bgr)
{
#ifdef VLN_AGENT_HAS_SEGMENT_TOOLS
  if (!model_) {loadModel();}
  if (!image_id_.empty() && image_id_ == pair_id) {return;}
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    throw std::invalid_argument("Segmentation input must be a BGR8 image");
  }
  image_id_.clear();
  image_size_ = {};
  model_->setImage(bgr.data, bgr.cols, bgr.rows, bgr.step[0]);
  image_size_ = bgr.size();
  image_id_ = pair_id;
#else
  (void)pair_id; (void)bgr;
  throw std::runtime_error("当前构建未链接 segment_tools");
#endif
}

SegmentMask Segmenter::predict(const InstancePrompt & input, cv::Size input_size)
{
#ifdef VLN_AGENT_HAS_SEGMENT_TOOLS
  if (!model_ || image_size_.empty() || input_size.empty()) {
    throw std::logic_error("Set the cached RGB-D frame before segmentation");
  }
  const float sx = float(image_size_.width) / input_size.width;
  const float sy = float(image_size_.height) / input_size.height;
  segment_tools::Prompt prompt;
  prompt.points.reserve(input.points.size());
  for (const auto & p : input.points) {
    prompt.points.push_back({
      std::clamp((p.x + 0.5f) * sx - 0.5f, 0.f, float(image_size_.width - 1)),
      std::clamp((p.y + 0.5f) * sy - 0.5f, 0.f, float(image_size_.height - 1)), p.label});
  }
  if (input.box) {
    const auto & b = *input.box;
    prompt.box = segment_tools::Box{b.x * sx, b.y * sy, (b.x + b.width) * sx, (b.y + b.height) * sy};
  }
  auto result = model_->predict(prompt);
  return {std::move(result.pixels), {result.width, result.height}, result.score};
#else
  (void)input; (void)input_size;
  throw std::runtime_error("当前构建未链接 segment_tools");
#endif
}
}  // namespace vln_agent::rgbd
