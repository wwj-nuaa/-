#include "infantry_aim/hik_camera.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#ifdef INFANTRY_AIM_HAS_MVS
#include <MvCameraControl.h>
#endif

namespace infantry_aim {

struct HikCamera::Implementation {
#ifdef INFANTRY_AIM_HAS_MVS
  void* handle = nullptr;
  bool opened = false;
  bool grabbing = false;
  std::vector<unsigned char> buffer;

  ~Implementation() {
    if (grabbing) MV_CC_StopGrabbing(handle);
    if (opened) MV_CC_CloseDevice(handle);
    if (handle) MV_CC_DestroyHandle(handle);
  }
#endif
};

HikCamera::HikCamera(CameraConfig config)
    : implementation_(std::make_unique<Implementation>()), config_(config) {}

HikCamera::~HikCamera() = default;

void HikCamera::open() {
#ifdef INFANTRY_AIM_HAS_MVS
  MV_CC_DEVICE_INFO_LIST list{};
  if (MV_CC_EnumDevices(MV_USB_DEVICE | MV_GIGE_DEVICE, &list) != MV_OK) {
    throw std::runtime_error("MVS could not enumerate cameras");
  }
  if (list.nDeviceNum != 1) {
    throw std::runtime_error("Connect exactly one Hikrobot USB3 Vision or GigE camera");
  }
  if (MV_CC_CreateHandle(&implementation_->handle, list.pDeviceInfo[0]) != MV_OK ||
      MV_CC_OpenDevice(implementation_->handle, MV_ACCESS_Exclusive, 0) != MV_OK) {
    throw std::runtime_error("MVS could not open the camera");
  }
  implementation_->opened = true;
  if (MV_CC_SetEnumValue(implementation_->handle, "TriggerMode", MV_TRIGGER_MODE_OFF) != MV_OK ||
      MV_CC_SetFloatValue(implementation_->handle, "ExposureTime",
                          static_cast<float>(config_.exposure_us)) != MV_OK ||
      MV_CC_SetFloatValue(implementation_->handle, "Gain",
                          static_cast<float>(config_.gain_db)) != MV_OK ||
      MV_CC_StartGrabbing(implementation_->handle) != MV_OK) {
    throw std::runtime_error("MVS could not configure or start image acquisition");
  }
  implementation_->grabbing = true;
#else
  throw std::runtime_error("This build has no Hikrobot MVS SDK. Configure with MVS_ROOT.");
#endif
}

cv::Mat HikCamera::grab_bgr(int timeout_ms) {
#ifdef INFANTRY_AIM_HAS_MVS
  if (!implementation_->grabbing) throw std::runtime_error("Camera is not open");
  MVCC_INTVALUE_EX width{};
  MVCC_INTVALUE_EX height{};
  if (MV_CC_GetIntValueEx(implementation_->handle, "Width", &width) != MV_OK ||
      MV_CC_GetIntValueEx(implementation_->handle, "Height", &height) != MV_OK) {
    throw std::runtime_error("MVS could not obtain image dimensions");
  }
  const auto size = static_cast<std::size_t>(width.nCurValue) * height.nCurValue * 3U;
  implementation_->buffer.resize(size);
  MV_FRAME_OUT_INFO_EX info{};
  if (MV_CC_GetImageForBGR(implementation_->handle, implementation_->buffer.data(),
                           static_cast<unsigned int>(implementation_->buffer.size()), &info,
                           timeout_ms) != MV_OK || info.nWidth == 0 || info.nHeight == 0) {
    throw std::runtime_error("MVS did not return a BGR image before timeout");
  }
  const std::size_t bytes = static_cast<std::size_t>(info.nWidth) * info.nHeight * 3U;
  if (bytes > implementation_->buffer.size()) throw std::runtime_error("Invalid MVS frame size");
  return cv::Mat(static_cast<int>(info.nHeight), static_cast<int>(info.nWidth), CV_8UC3,
                 implementation_->buffer.data()).clone();
#else
  (void)timeout_ms;
  throw std::runtime_error("This build has no Hikrobot MVS SDK. Configure with MVS_ROOT.");
#endif
}

}  // namespace infantry_aim

