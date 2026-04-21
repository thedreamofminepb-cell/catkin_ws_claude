#include "controlcan.h"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <mutex>
#include <string>
#include <vector>
#include <fcntl.h>

namespace {

constexpr int kMaxDevices = 8;

struct CanDevice {
  int fd = -1;
  bool opened = false;
  std::string if_name;
  VCI_INIT_CONFIG init_config{};
};

std::array<CanDevice, kMaxDevices> g_devices;
std::mutex g_devices_mutex;

// Helper to resolve default interface name for the given device index.
std::string ResolveInterfaceName(DWORD device_ind) {
  const char* env_key_prefix = "CONTROLCAN_IFACE";
  if (device_ind < 10) {
    std::string key = std::string(env_key_prefix) + std::to_string(device_ind);
    if (const char* env_val = std::getenv(key.c_str())) {
      return env_val;
    }
  }

  // Fallback to canX naming convention.
  char buf[IFNAMSIZ] = {};
  std::snprintf(buf, sizeof(buf), "can%u", device_ind);
  return buf;
}

bool EnsureInterfaceIndex(int fd, const std::string& name, struct ifreq* ifr) {
  std::memset(ifr, 0, sizeof(*ifr));
  std::strncpy(ifr->ifr_name, name.c_str(), IFNAMSIZ - 1);
  if (ioctl(fd, SIOCGIFINDEX, ifr) < 0) {
    return false;
  }
  return true;
}

bool ConfigureNonBlocking(int fd) {
  int flags = fcntl(fd, F_GETFL, 0);
  if (flags < 0) {
    return false;
  }
  if (fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
    return false;
  }
  return true;
}

bool ConfigureFilters(const CanDevice& device) {
  if (device.fd < 0) {
    return false;
  }

  // When Filter == 0 -> dual filter, 1 -> single, 2 -> all, 3 -> all extended.
  // The SDK user's code sets Filter=2 meaning accept all. We emulate the common
  // subset of behaviour; more advanced configuration can be added later.
  if (device.init_config.Filter == 2) {
    int recv_own_msgs = 0;
    setsockopt(device.fd, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS,
               &recv_own_msgs, sizeof(recv_own_msgs));
    return true;
  }

  std::vector<can_filter> filters;
  can_filter filter{};
  filter.can_id = device.init_config.AccCode;
  filter.can_mask = device.init_config.AccMask;
  filters.push_back(filter);

  const auto* data = filters.data();
  socklen_t len = static_cast<socklen_t>(filters.size() * sizeof(can_filter));
  if (setsockopt(device.fd, SOL_CAN_RAW, CAN_RAW_FILTER, data, len) < 0) {
    return false;
  }
  return true;
}

DWORD MakeStatus(bool ok) {
  return ok ? STATUS_OK : STATUS_ERR;
}

VCI_CAN_OBJ ConvertFrame(const can_frame& frame) {
  VCI_CAN_OBJ obj{};
  obj.ID = frame.can_id & CAN_EFF_MASK;
  obj.TimeStamp = 0;
  obj.TimeFlag = 0;
  obj.SendType = 0;
  obj.RemoteFlag = (frame.can_id & CAN_RTR_FLAG) ? 1 : 0;
  obj.ExternFlag = (frame.can_id & CAN_EFF_FLAG) ? 1 : 0;
  obj.DataLen = frame.can_dlc;
  std::memcpy(obj.Data, frame.data, frame.can_dlc);
  return obj;
}

bool ConvertToFrame(const VCI_CAN_OBJ& obj, can_frame* frame) {
  if (obj.DataLen > 8) {
    return false;
  }
  frame->can_id = obj.ID;
  if (obj.ExternFlag) {
    frame->can_id |= CAN_EFF_FLAG;
  }
  if (obj.RemoteFlag) {
    frame->can_id |= CAN_RTR_FLAG;
  }
  frame->can_dlc = obj.DataLen;
  std::memcpy(frame->data, obj.Data, frame->can_dlc);
  return true;
}

CanDevice* GetDevice(DWORD device_ind) {
  if (device_ind >= g_devices.size()) {
    return nullptr;
  }
  return &g_devices[device_ind];
}

}  // namespace

extern "C" {

DWORD VCI_OpenDevice(DWORD DeviceType, DWORD DeviceInd, DWORD Reserved) {
  (void)DeviceType;
  (void)Reserved;

  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device) {
    return STATUS_ERR;
  }
  if (device->opened) {
    return STATUS_OK;
  }

  int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) {
    return STATUS_ERR;
  }

  device->if_name = ResolveInterfaceName(DeviceInd);
  struct ifreq ifr;
  if (!EnsureInterfaceIndex(fd, device->if_name, &ifr)) {
    close(fd);
    return STATUS_ERR;
  }

  struct sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
    close(fd);
    return STATUS_ERR;
  }

  if (!ConfigureNonBlocking(fd)) {
    close(fd);
    return STATUS_ERR;
  }

  device->fd = fd;
  device->opened = true;
  device->init_config = VCI_INIT_CONFIG{};
  return STATUS_OK;
}

DWORD VCI_CloseDevice(DWORD DeviceType, DWORD DeviceInd) {
  (void)DeviceType;
  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device || !device->opened) {
    return STATUS_ERR;
  }
  close(device->fd);
  device->fd = -1;
  device->opened = false;
  device->if_name.clear();
  device->init_config = VCI_INIT_CONFIG{};
  return STATUS_OK;
}

DWORD VCI_InitCAN(DWORD DeviceType,
                  DWORD DeviceInd,
                  DWORD CANInd,
                  PVCI_INIT_CONFIG pInitConfig) {
  (void)DeviceType;
  (void)CANInd;
  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device || !device->opened) {
    return STATUS_ERR;
  }
  if (pInitConfig) {
    device->init_config = *pInitConfig;
  } else {
    device->init_config = VCI_INIT_CONFIG{};
  }
  return MakeStatus(ConfigureFilters(*device));
}

DWORD VCI_ReadBoardInfo(DWORD DeviceType,
                        DWORD DeviceInd,
                        PVCI_BOARD_INFO pInfo) {
  (void)DeviceType;
  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device || !device->opened || !pInfo) {
    return STATUS_ERR;
  }

  std::memset(pInfo, 0, sizeof(*pInfo));
  pInfo->can_Num = 1;
  std::snprintf(pInfo->str_hw_Type,
                sizeof(pInfo->str_hw_Type),
                "socketcan:%s",
                device->if_name.c_str());
  return STATUS_OK;
}

DWORD VCI_ReadErrInfo(DWORD DeviceType,
                      DWORD DeviceInd,
                      DWORD CANInd,
                      PVCI_ERR_INFO pErrInfo) {
  (void)DeviceType;
  (void)CANInd;
  if (pErrInfo) {
    std::memset(pErrInfo, 0, sizeof(*pErrInfo));
  }
  return STATUS_OK;
}

DWORD VCI_ReadCANStatus(DWORD DeviceType,
                        DWORD DeviceInd,
                        DWORD CANInd,
                        PVCI_CAN_STATUS pCANStatus) {
  (void)DeviceType;
  (void)CANInd;
  if (pCANStatus) {
    std::memset(pCANStatus, 0, sizeof(*pCANStatus));
  }
  return STATUS_OK;
}

DWORD VCI_GetReference(DWORD DeviceType,
                       DWORD DeviceInd,
                       DWORD CANInd,
                       DWORD RefType,
                       PVOID pData) {
  (void)DeviceType;
  (void)DeviceInd;
  (void)CANInd;
  (void)RefType;
  (void)pData;
  return STATUS_ERR;
}

DWORD VCI_SetReference(DWORD DeviceType,
                       DWORD DeviceInd,
                       DWORD CANInd,
                       DWORD RefType,
                       PVOID pData) {
  (void)DeviceType;
  (void)DeviceInd;
  (void)CANInd;
  (void)RefType;
  (void)pData;
  return STATUS_ERR;
}

ULONG VCI_GetReceiveNum(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd) {
  (void)DeviceType;
  (void)CANInd;
  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device || !device->opened) {
    return 0;
  }
  int bytes_available = 0;
  if (ioctl(device->fd, FIONREAD, &bytes_available) < 0) {
    return 0;
  }
  if (bytes_available <= 0) {
    return 0;
  }
  return static_cast<ULONG>(bytes_available / static_cast<int>(sizeof(can_frame)));
}

DWORD VCI_ClearBuffer(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd) {
  (void)DeviceType;
  (void)CANInd;
  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device || !device->opened) {
    return STATUS_ERR;
  }

  can_frame frame{};
  while (read(device->fd, &frame, sizeof(frame)) > 0) {
    // Drain the socket.
  }
  return STATUS_OK;
}

DWORD VCI_StartCAN(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd) {
  (void)DeviceType;
  (void)CANInd;
  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device || !device->opened) {
    return STATUS_ERR;
  }
  return MakeStatus(ConfigureFilters(*device));
}

DWORD VCI_ResetCAN(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd) {
  (void)DeviceType;
  (void)CANInd;
  return VCI_ClearBuffer(DeviceType, DeviceInd, CANInd);
}

ULONG VCI_Transmit(DWORD DeviceType,
                   DWORD DeviceInd,
                   DWORD CANInd,
                   PVCI_CAN_OBJ pSend,
                   UINT Len) {
  (void)DeviceType;
  (void)CANInd;
  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device || !device->opened || !pSend) {
    return 0;
  }

  ULONG sent = 0;
  for (UINT i = 0; i < Len; ++i) {
    can_frame frame{};
    if (!ConvertToFrame(pSend[i], &frame)) {
      continue;
    }

    if (write(device->fd, &frame, sizeof(frame)) == sizeof(frame)) {
      ++sent;
    }
  }
  return sent;
}

ULONG VCI_Receive(DWORD DeviceType,
                  DWORD DeviceInd,
                  DWORD CANInd,
                  PVCI_CAN_OBJ pReceive,
                  UINT Len,
                  INT WaitTime) {
  (void)DeviceType;
  (void)CANInd;
  if (!pReceive || Len == 0) {
    return 0;
  }

  std::lock_guard<std::mutex> lock(g_devices_mutex);
  CanDevice* device = GetDevice(DeviceInd);
  if (!device || !device->opened) {
    return 0;
  }

  auto wait_for_frames = [&](int timeout_ms) -> bool {
    if (timeout_ms <= 0) {
      return true;
    }
    struct pollfd pfd;
    pfd.fd = device->fd;
    pfd.events = POLLIN;
    return poll(&pfd, 1, timeout_ms) > 0;
  };

  if (!wait_for_frames(WaitTime)) {
    return 0;
  }

  ULONG received = 0;
  can_frame frame{};
  while (received < Len) {
    ssize_t bytes = read(device->fd, &frame, sizeof(frame));
    if (bytes < 0) {
      // Non-blocking mode: EWOULDBLOCK/EAGAIN simply means no more data.
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      }
      return received;
    }
    if (bytes == sizeof(frame)) {
      pReceive[received++] = ConvertFrame(frame);
    } else {
      break;
    }
  }
  return received;
}

}  // extern "C"


