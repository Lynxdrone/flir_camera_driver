// -*-c++-*--------------------------------------------------------------------
// Copyright 2023 Bernd Pfrommer <bernd.pfrommer@gmail.com>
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

#ifndef SPINNAKER_SYNCHRONIZED_CAMERA_DRIVER__SYNCHRONIZED_CAMERA_DRIVER_HPP_
#define SPINNAKER_SYNCHRONIZED_CAMERA_DRIVER__SYNCHRONIZED_CAMERA_DRIVER_HPP_

#include <atomic>
#include <condition_variable>
#include <deque>
#include <image_transport/image_transport.hpp>
#include <map>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <spinnaker_camera_driver/camera.hpp>
#include <spinnaker_camera_driver/lifecycle_types.hpp>
#include <spinnaker_synchronized_camera_driver/time_keeper.hpp>
#include <thread>
#include <unordered_map>

namespace spinnaker_camera_driver
{
class ExposureController;
}

namespace spinnaker_synchronized_camera_driver
{
class TimeEstimator;
class SynchronizedCameraDriver : public NodeType
{
public:
  using CameraInfoManager = camera_info_manager::CameraInfoManager;
  using ImageTransport = image_transport::ImageTransport;
  explicit SynchronizedCameraDriver(const rclcpp::NodeOptions & options);
  ~SynchronizedCameraDriver();
  bool update(size_t idx, uint64_t hostTime, double dt, uint64_t * frameTime);
  // ---- software trigger mode
  bool isSoftwareTriggered() const { return (softwareTriggerRate_ > 0); }
  bool updateSoftwareTriggered(
    size_t idx, uint64_t hostTime, uint64_t imageTime, uint64_t * frameTime);

#ifdef IMAGE_TRANSPORT_SUPPORTS_LIFECYCLE_NODE
protected:
  void preShutdown();
  CbReturn on_configure(const LCState & state) override;
  CbReturn on_activate(const LCState & state) override;
  CbReturn on_deactivate(const LCState & state) override;
  CbReturn on_cleanup(const LCState & state) override;
  CbReturn on_shutdown(const LCState & state) override;
  CbReturn on_error(const LCState & state) override;
#endif

private:
  bool createCameras();
  bool createExposureControllers();
  void destroyCameras();
  void destroyExposureControllers();
  void printStatus();
  bool configure();
  bool activate();
  bool deactivate();
  bool deconfigure();
  void shutdown();
  void startTriggerThread();
  void stopTriggerThread();
  void triggerLoop();
  void fireTrigger();
  bool allCamerasSynced() const;
  // ----- software trigger types
  struct Trigger
  {
    uint64_t seq{0};
    uint64_t stamp{0};               // header stamp assigned to all frames of this trigger
    std::vector<uint64_t> camTime;  // host time when the trigger was sent to camera i
  };
  struct CamSync
  {
    bool synced{false};
    int64_t offset{0};  // camera clock - host clock [ns]
    uint64_t lastSeq{0};
    size_t numFail{0};
  };
  enum class SyncState { DRAIN, WAIT_FIRST, RUNNING };
  // ----- variables --
  std::shared_ptr<ImageTransport> imageTransport_;
  std::map<const std::string, std::shared_ptr<spinnaker_camera_driver::Camera>> cameras_;
  std::vector<std::shared_ptr<spinnaker_camera_driver::Camera>> cameraVec_;  // in index order
  std::vector<std::shared_ptr<CameraInfoManager>> infoManagers_;
  std::vector<std::shared_ptr<TimeKeeper>> timeKeepers_;
  rclcpp::TimerBase::SharedPtr statusTimer_;
  double avgFrameInterval_{-1};
  std::mutex mutex_;
  size_t numUpdatesRequired_{0};
  size_t numUpdatesReceived_{0};
  std::shared_ptr<TimeEstimator> timeEstimator_;
  std::unordered_map<std::string, std::shared_ptr<spinnaker_camera_driver::ExposureController>>
    exposureControllers_;
  rclcpp::TimerBase::SharedPtr timer_;
  // ----- software trigger
  double softwareTriggerRate_{0};  // [Hz], <= 0 means: external (hardware) trigger
  int64_t triggerTimeOffset_{0};   // [ns] added to the trigger time to form the header stamp
  std::shared_ptr<std::thread> triggerThread_;
  std::atomic<bool> keepTriggering_{false};
  std::mutex triggerMutex_;
  std::condition_variable triggerCv_;
  std::deque<Trigger> triggers_;
  std::vector<CamSync> camSync_;
  SyncState syncState_{SyncState::DRAIN};
  bool needSync_{true};
  uint64_t triggerSeq_{0};
  size_t numTriggerFailures_{0};
  // trigger command timing statistics (protected by triggerMutex_)
  std::vector<double> trigCmdSum_, trigCmdMax_;  // per camera, [ns]
  double trigSpreadSum_{0}, trigSpreadMax_{0};   // first to last camera, [ns]
  size_t trigCount_{0};
};
}  // namespace spinnaker_synchronized_camera_driver
#endif  // SPINNAKER_SYNCHRONIZED_CAMERA_DRIVER__SYNCHRONIZED_CAMERA_DRIVER_HPP_
