#ifndef UHD_BACKEND_HPP
#define UHD_BACKEND_HPP

#include "RadioBackend.hpp"

namespace radio {

/** @brief Open a USRP and apply its configured clock and time sources. */
IDevicePtr make_uhd_device(const DeviceConfig& cfg);

} // namespace radio
#endif // UHD_BACKEND_HPP
