#ifndef OMNI_SDR_BACKEND_HPP
#define OMNI_SDR_BACKEND_HPP

#include "RadioBackend.hpp"

namespace radio {

/** @brief Open an OmniCore SDR USB radio using the native OmniCore Host library. */
IDevicePtr make_omnisdr_device(const DeviceConfig& cfg);

} // namespace radio
#endif // OMNI_SDR_BACKEND_HPP
