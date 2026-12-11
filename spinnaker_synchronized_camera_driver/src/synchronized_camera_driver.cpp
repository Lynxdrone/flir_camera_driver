// -*-c++-*--------------------------------------------------------------------
// Copyright 2024 Bernd Pfrommer <bernd.pfrommer@gmail.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <image_transport/image_transport.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <spinnaker_camera_driver/exposure_controller.hpp>
#include <spinnaker_camera_driver/lifecycle_types.hpp>
#include <spinnaker_camera_driver/utils.hpp>
#include <spinnaker_synchronized_camera_driver/exposure_controller_factory.hpp>
#include <spinnaker_synchronized_camera_driver/logging.hpp>
#include <spinnaker_synchronized_camera_driver/synchronized_camera_driver.hpp>
#include <spinnaker_synchronized_camera_driver/time_estimator.hpp>

namespace spinnaker_synchronized_camera_driver
{
static uint64_t hostTimeNow()
{
  // must be the same clock that the spinnaker wrapper uses to stamp frame arrival
  return (static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::high_resolution_clock::now().time_since_epoch())
                                  .count()));
}

SynchronizedCameraDriver::SynchronizedCameraDriver(const rclcpp::NodeOptions & options)
: NodeType("sync_cam_driver", options), timeEstimator_(new TimeEstimator())
{
  softwareTriggerRate_ = declare_parameter<double>("software_trigger_rate", 0.0);
  triggerTimeOffset_ =
    static_cast<int64_t>(declare_parameter<double>("software_trigger_time_offset", 0.0) * 1e9);
  if (isSoftwareTriggered()) {
    LOG_INFO(
      "using software trigger at " << softwareTriggerRate_ << " Hz, time offset: "
                                   << triggerTimeOffset_ * 1e-9 << " s");
  }
#ifdef IMAGE_TRANSPORT_SUPPORTS_LIFECYCLE_NODE
  imageTransport_ = std::make_shared<ImageTransport>(image_transport::RequiredInterfaces(*this));
  get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    std::bind(&SynchronizedCameraDriver::preShutdown, this));
  if (declare_parameter("auto_start", true)) {
    // defer because one cannot call some of the required methods inside the constructor
    timer_ = create_wall_timer(std::chrono::microseconds(0), [this]() -> void {
      timer_->cancel();
      rclcpp_lifecycle::LifecycleNode::configure();
      rclcpp_lifecycle::LifecycleNode::activate();
    });
  }
#else
  imageTransport_ = std::make_shared<ImageTransport>(
    std::shared_ptr<SynchronizedCameraDriver>(this, [](auto *) {}));
  if (configure()) {
    activate();
  }
#endif
}

SynchronizedCameraDriver::~SynchronizedCameraDriver() { shutdown(); }

bool SynchronizedCameraDriver::configure()
{
  if (!createExposureControllers()) {
    return (false);
  }
  if (!createCameras()) {
    return (false);
  }
  for (auto & c : cameras_) {
    if (!c.second->configure()) {
      return (false);
    }
  }
  return (true);
}

bool SynchronizedCameraDriver::activate()
{
  for (auto & c : cameras_) {
    if (!c.second->activate()) {
      return (false);
    }
  }
  statusTimer_ = rclcpp::create_timer(
    this, this->get_clock(), rclcpp::Duration(5, 0),
    std::bind(&SynchronizedCameraDriver::printStatus, this));
  if (isSoftwareTriggered()) {
    startTriggerThread();
  }
  return (true);
}

bool SynchronizedCameraDriver::deactivate()
{
  stopTriggerThread();  // must stop before cameras stop streaming
  for (auto & c : cameras_) {
    if (!c.second->deactivate()) {
      return (false);
    }
  }
  if (statusTimer_ && !statusTimer_->is_canceled()) {
    statusTimer_->cancel();
  }
  return (true);
}

bool SynchronizedCameraDriver::deconfigure()
{
  for (auto & c : cameras_) {
    if (!c.second->deconfigure()) {
      return (false);
    }
  }
  destroyCameras();
  destroyExposureControllers();
  return (true);
}

void SynchronizedCameraDriver::shutdown()
{
  if (timer_) {
    timer_->cancel();
    timer_->reset();
  }
  (void)deactivate();
  (void)deconfigure();
}

void SynchronizedCameraDriver::printStatus()
{
  if (numUpdatesReceived_ < numUpdatesRequired_) {
    LOG_INFO("waiting for accurate frequency, current estimate: " << 1.0 / avgFrameInterval_);
    return;
  }

  struct TKInfo
  {
    explicit TKInfo(const std::string & n, double off, double jit, int64_t d, size_t i)
    : name(n), offset(off), jitter(jit), dropped(d), incomplete(i)
    {
    }
    std::string name;
    double offset;
    double jitter;
    int64_t dropped;
    size_t incomplete;
  };
  std::vector<TKInfo> tki;
  double dt = 0;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    dt = avgFrameInterval_;
    for (auto & tk : timeKeepers_) {
      tki.push_back(TKInfo(
        tk->getName(), tk->getOffsetAverage() / dt, std::sqrt(tk->getOffsetVariance()) / dt,
        tk->getNumFramesDropped(), tk->getNumFramesIncomplete()));
      tk->clearStatistics();
    }
  }
  if (isSoftwareTriggered()) {
    // offset = mean frame arrival latency after trigger, jitter = its std dev
    LOG_INFO_FMT(
      "------ software trigger: %10.3f Hz, trigger failures: %zu", 1.0 / dt, numTriggerFailures_);
    numTriggerFailures_ = 0;
    {
      std::unique_lock<std::mutex> lock(triggerMutex_);
      if (trigCount_ > 0) {
        std::string cmdStr;
        for (size_t i = 0; i < trigCmdSum_.size() && i < cameraVec_.size(); i++) {
          char buf[128];
          snprintf(
            buf, sizeof(buf), " %s %.3f/%.3f", cameraVec_[i]->getName().c_str(),
            trigCmdSum_[i] / trigCount_ * 1e-6, trigCmdMax_[i] * 1e-6);
          cmdStr += buf;
        }
        LOG_INFO_FMT(
          "trigger command [ms] mean/max:%s, first->last camera %.3f/%.3f", cmdStr.c_str(),
          trigSpreadSum_ / trigCount_ * 1e-6, trigSpreadMax_ * 1e-6);
      }
      std::fill(trigCmdSum_.begin(), trigCmdSum_.end(), 0);
      std::fill(trigCmdMax_.begin(), trigCmdMax_.end(), 0);
      trigSpreadSum_ = trigSpreadMax_ = 0;
      trigCount_ = 0;
    }
    LOG_INFO_FMT("%-16s %4s %4s %11s %11s", "camera", "drop", "icmp", "latency", "jitter");
    for (auto & tk : tki) {
      LOG_INFO_FMT(
        "%-16s %4ld %4zu %8.3f ms %8.3f ms", tk.name.c_str(), tk.dropped, tk.incomplete,
        tk.offset * dt * 1e3, tk.jitter * dt * 1e3);
    }
    return;
  }
  LOG_INFO_FMT("------ frequency: %10.3f Hz", 1.0 / dt);
  LOG_INFO_FMT("%-8s %4s %4s %9s %9s", "camera", "drop", "icmp", "offset", "jitter");
  for (auto & tk : tki) {
    LOG_INFO_FMT(
      "%-8s %4ld %4zu %8.2f%% %8.2f%%", tk.name.c_str(), tk.dropped, tk.incomplete, tk.offset * 100,
      tk.jitter * 100);
  }
}

bool SynchronizedCameraDriver::createExposureControllers()
{
  using svec = std::vector<std::string>;
  const svec controllers = this->declare_parameter<svec>("exposure_controllers", svec());
  for (const auto & c : controllers) {
    const std::string type = this->declare_parameter<std::string>(c + ".type", "");
    if (!type.empty()) {
      exposureControllers_.insert(
        {c,
         exposure_controller_factory::newInstance(type, c, this->get_node_parameters_interface())});
      LOG_INFO("created exposure controller: " << c);
    } else {
      BOMB_OUT("no controller type specified for controller " << c);
    }
  }
  // allow the exposure controllers to link to each other.
  for (auto & c : exposureControllers_) {
    c.second->link(exposureControllers_);
  }
  return (true);
}

bool SynchronizedCameraDriver::createCameras()
{
  using svec = std::vector<std::string>;
  const svec cameras = this->declare_parameter<svec>("cameras", svec());
  if (cameras.empty()) {
    BOMB_OUT("no cameras configured for synchronized driver!");
  }
  for (size_t i = 0; i < cameras.size(); i++) {
    const auto & c = cameras[i];
#ifdef IMAGE_TRANSPORT_SUPPORTS_NODE_INTERFACES
    auto mgr = spinnaker_camera_driver::utils::makeCameraInfoManager(
      get_node_base_interface(), get_node_parameters_interface(), get_node_logging_interface(),
      get_node_services_interface(), c, c + ".camerainfo_url", 10);
#else
    auto mgr =
      spinnaker_camera_driver::utils::makeCameraInfoManager(this, c, c + ".camerainfo_url");
#endif
    infoManagers_.push_back(mgr);
    auto cam = std::make_shared<spinnaker_camera_driver::Camera>(
      get_node_base_interface(), get_node_parameters_interface(), get_node_logging_interface(),
      get_node_timers_interface(), get_node_clock_interface(), get_node_topics_interface(),
      get_node_services_interface(), imageTransport_.get(), mgr.get(), c, c, false);
    cameras_.insert({c, cam});
    cameraVec_.push_back(cam);
    timeKeepers_.push_back(std::make_shared<TimeKeeper>(i, c, this));
    cam->setSynchronizer(timeKeepers_.back());
    // set exposure controller if configured
    const auto ctrlName = this->declare_parameter<std::string>(c + ".exposure_controller_name", "");
    if (!ctrlName.empty()) {
      auto it = exposureControllers_.find(ctrlName);
      if (it == exposureControllers_.end()) {
        BOMB_OUT("unknown exposure controller: " << ctrlName);
      }
      it->second->addCamera(cam);
      cam->setExposureController(it->second);
    }
  }
  numUpdatesRequired_ = cameras.size() * 3;
  if (isSoftwareTriggered()) {
    // frame interval is known exactly, no need to estimate it
    avgFrameInterval_ = 1.0 / softwareTriggerRate_;
    numUpdatesReceived_ = numUpdatesRequired_;
  }
  return (true);
}

void SynchronizedCameraDriver::destroyExposureControllers() { exposureControllers_.clear(); }

void SynchronizedCameraDriver::destroyCameras()
{
  cameras_.clear();
  cameraVec_.clear();
  timeKeepers_.clear();
  infoManagers_.clear();
}

bool SynchronizedCameraDriver::update(
  size_t idx, uint64_t hostTime, double dt, uint64_t * frameTime)
{
  std::unique_lock<std::mutex> lock(mutex_);
  constexpr double NUM_FRAMES_TO_AVG = 20.0;
  constexpr double alpha = 1.0 / NUM_FRAMES_TO_AVG;
  dt = std::max(1e-6, dt);
  avgFrameInterval_ =
    (avgFrameInterval_ < 0) ? dt : (avgFrameInterval_ * (1.0 - alpha) + alpha * dt);
  if (numUpdatesReceived_ < numUpdatesRequired_) {
    numUpdatesReceived_++;
    if (numUpdatesReceived_ >= numUpdatesRequired_) {
      timeEstimator_->initialize(hostTime, avgFrameInterval_);
    }
    *frameTime = hostTime;
    return (true);
  }
  const bool gotTime = timeEstimator_->update(idx, hostTime, frameTime);
  return (gotTime);
}

// ------------------------------------------------------------------
// Software trigger
//
// A thread sends the TriggerSoftware command to all cameras back to back
// and records the host time at which each command was sent. All frames
// resulting from the same trigger get the identical header stamp
// (mean trigger time + software_trigger_time_offset), so the stamps
// carry no transport/arrival jitter.
//
// Frames are associated with triggers via the camera's own clock (chunk
// time stamp): camera_time - trigger_host_time is constant up to small
// jitter, so missed triggers or dropped frames do not mess up the
// association. The offset is learned by firing a single isolated trigger
// (after draining all frames in flight) and is then tracked slowly to
// follow camera clock drift.
// ------------------------------------------------------------------

void SynchronizedCameraDriver::startTriggerThread()
{
  stopTriggerThread();
  {
    std::unique_lock<std::mutex> lock(triggerMutex_);
    camSync_.assign(cameraVec_.size(), CamSync());
    triggers_.clear();
    needSync_ = true;
    syncState_ = SyncState::DRAIN;
  }
  keepTriggering_ = true;
  triggerThread_ = std::make_shared<std::thread>(&SynchronizedCameraDriver::triggerLoop, this);
}

void SynchronizedCameraDriver::stopTriggerThread()
{
  keepTriggering_ = false;
  triggerCv_.notify_all();
  if (triggerThread_) {
    triggerThread_->join();
    triggerThread_.reset();
  }
}

bool SynchronizedCameraDriver::allCamerasSynced() const
{
  for (const auto & cs : camSync_) {
    if (!cs.synced) {
      return (false);
    }
  }
  return (true);
}

void SynchronizedCameraDriver::fireTrigger()
{
  Trigger tr;
  tr.camTime.resize(cameraVec_.size(), 0);
  std::vector<double> cmd(cameraVec_.size(), 0);
  double sum = 0;
  for (size_t i = 0; i < cameraVec_.size(); i++) {
    const uint64_t t0 = hostTimeNow();
    if (!cameraVec_[i]->softwareTrigger()) {
      numTriggerFailures_++;
    }
    const uint64_t t1 = hostTimeNow();
    cmd[i] = static_cast<double>(t1 - t0);
    tr.camTime[i] = t0 + (t1 - t0) / 2;  // command arrives roughly half way
    sum += static_cast<double>(tr.camTime[i] - tr.camTime[0]);
  }
  tr.stamp = tr.camTime[0] + static_cast<int64_t>(sum / cameraVec_.size()) + triggerTimeOffset_;
  std::unique_lock<std::mutex> lock(triggerMutex_);
  if (trigCmdSum_.size() != cmd.size()) {
    trigCmdSum_.assign(cmd.size(), 0);
    trigCmdMax_.assign(cmd.size(), 0);
  }
  for (size_t i = 0; i < cmd.size(); i++) {
    trigCmdSum_[i] += cmd[i];
    trigCmdMax_[i] = std::max(trigCmdMax_[i], cmd[i]);
  }
  const double spread = static_cast<double>(tr.camTime.back() - tr.camTime.front());
  trigSpreadSum_ += spread;
  trigSpreadMax_ = std::max(trigSpreadMax_, spread);
  trigCount_++;
  tr.seq = ++triggerSeq_;
  triggers_.push_back(tr);
  while (triggers_.size() > 64) {
    triggers_.pop_front();
  }
}

void SynchronizedCameraDriver::triggerLoop()
{
  using clk = std::chrono::steady_clock;
  const auto period = std::chrono::duration_cast<clk::duration>(
    std::chrono::duration<double>(1.0 / softwareTriggerRate_));
  auto next = clk::now();
  while (keepTriggering_) {
    bool sync = false;
    {
      std::unique_lock<std::mutex> lock(triggerMutex_);
      sync = needSync_;
    }
    if (sync) {
      // 1) stop triggering and let all frames in flight arrive (and be dropped)
      {
        std::unique_lock<std::mutex> lock(triggerMutex_);
        syncState_ = SyncState::DRAIN;
        triggers_.clear();
        for (auto & cs : camSync_) {
          cs = CamSync();
        }
        triggerCv_.wait_for(lock, std::chrono::milliseconds(200), [this] {
          return (!keepTriggering_);
        });
        if (!keepTriggering_) {
          break;
        }
        syncState_ = SyncState::WAIT_FIRST;
      }
      // 2) fire a single isolated trigger: each camera's next frame belongs to it
      fireTrigger();
      std::unique_lock<std::mutex> lock(triggerMutex_);
      const bool ok = triggerCv_.wait_for(lock, std::chrono::milliseconds(1000), [this] {
        return (!keepTriggering_ || allCamerasSynced());
      });
      if (!keepTriggering_) {
        break;
      }
      if (!ok) {
        LOG_WARN("not all cameras responded to sync trigger, retrying...");
        continue;
      }
      needSync_ = false;
      syncState_ = SyncState::RUNNING;
      LOG_INFO("software trigger synchronized all cameras");
      next = clk::now() + period;
    }
    std::this_thread::sleep_until(next);
    if (!keepTriggering_) {
      break;
    }
    fireTrigger();
    next += period;
    const auto now = clk::now();
    if (now > next) {  // fell behind badly, don't try to catch up with a burst
      next = now + period;
    }
  }
}

bool SynchronizedCameraDriver::updateSoftwareTriggered(
  size_t idx, uint64_t hostTime, uint64_t imageTime, uint64_t * frameTime)
{
  std::unique_lock<std::mutex> lock(triggerMutex_);
  if (idx >= camSync_.size() || triggers_.empty() || syncState_ == SyncState::DRAIN) {
    return (false);
  }
  if (imageTime == 0) {
    LOG_ERROR("frame has no camera time stamp, enable chunk_enable_timestamp!");
    return (false);
  }
  CamSync & cs = camSync_[idx];
  if (syncState_ == SyncState::WAIT_FIRST) {
    const Trigger & tr = triggers_.back();
    if (cs.synced || hostTime < tr.camTime[idx]) {
      return (false);  // extra or stale frame
    }
    cs.offset = static_cast<int64_t>(imageTime - tr.camTime[idx]);
    cs.lastSeq = tr.seq;
    cs.synced = true;
    *frameTime = tr.stamp;
    triggerCv_.notify_all();
    return (true);
  }
  // running: find the trigger that best explains the camera time stamp
  if (!cs.synced) {
    return (false);
  }
  const Trigger * best = nullptr;
  int64_t bestRes = 0;
  for (const auto & tr : triggers_) {
    if (tr.seq <= cs.lastSeq) {
      continue;
    }
    const int64_t res = static_cast<int64_t>(imageTime - tr.camTime[idx]) - cs.offset;
    if (!best || std::llabs(res) < std::llabs(bestRes)) {
      best = &tr;
      bestRes = res;
    }
  }
  const int64_t maxRes = static_cast<int64_t>(0.25e9 / softwareTriggerRate_);  // 1/4 period
  if (!best || std::llabs(bestRes) > maxRes) {
    if (++cs.numFail >= 5) {
      LOG_WARN("lost trigger association for camera " << idx << ", resynchronizing");
      needSync_ = true;
    }
    return (false);
  }
  cs.numFail = 0;
  cs.offset += bestRes / 20;  // track camera clock drift
  cs.lastSeq = best->seq;
  *frameTime = best->stamp;
  return (true);
}

#ifdef IMAGE_TRANSPORT_SUPPORTS_LIFECYCLE_NODE

void SynchronizedCameraDriver::preShutdown()
{
  LOG_INFO("running preShutdown()");
  rclcpp_lifecycle::LifecycleNode::shutdown();
}

CbReturn SynchronizedCameraDriver::on_configure(const LCState & s)
{
  LOG_INFO("requested configure()");
  const auto ret = NodeType::on_configure(s);
  if (ret != CbReturn::SUCCESS) {
    return (ret);
  }
  return (configure() ? CbReturn::SUCCESS : CbReturn::FAILURE);
}

CbReturn SynchronizedCameraDriver::on_activate(const LCState & s)
{
  LOG_INFO("requested activate()");
  const auto ret = NodeType::on_activate(s);
  if (ret != CbReturn::SUCCESS) {
    return (ret);
  }
  return (activate() ? CbReturn::SUCCESS : CbReturn::FAILURE);
}

CbReturn SynchronizedCameraDriver::on_deactivate(const LCState & s)
{
  LOG_INFO("requested deactivate()");
  const auto ret = NodeType::on_deactivate(s);
  if (ret != CbReturn::SUCCESS) {
    return (ret);
  }
  return (deactivate() ? CbReturn::SUCCESS : CbReturn::FAILURE);
}

CbReturn SynchronizedCameraDriver::on_cleanup(const LCState & s)
{
  LOG_INFO("requested cleanup()");
  const auto ret = NodeType::on_cleanup(s);
  if (ret != CbReturn::SUCCESS) {
    return (ret);
  }
  return (deconfigure() ? CbReturn::SUCCESS : CbReturn::FAILURE);
}

CbReturn SynchronizedCameraDriver::on_shutdown(const LCState & state)
{
  LOG_INFO("requested shutdown()");
  auto ret = NodeType::on_shutdown(state);
  if (ret != CbReturn::SUCCESS) {
    return (ret);
  }
  shutdown();
  return CbReturn::SUCCESS;
}

CbReturn SynchronizedCameraDriver::on_error(const LCState & state)
{
  LOG_ERROR("got error state: " << state.label());
  return (CbReturn::FAILURE);
}
#endif

}  // namespace spinnaker_synchronized_camera_driver

RCLCPP_COMPONENTS_REGISTER_NODE(spinnaker_synchronized_camera_driver::SynchronizedCameraDriver)
