#include "RadioBackend.hpp"

#include <map>
#include <mutex>

#ifdef OPENISAC_RADIO_UHD
#include "UhdBackend.hpp"
#endif
#ifdef OPENISAC_RADIO_SIM
#include "SimBackend.hpp"
#endif
#ifdef OPENISAC_RADIO_XR1710G
#include "Xr1710gBackend.hpp"
#endif
#ifdef OPENISAC_RADIO_OMNISDR
#include "OmniSdrBackend.hpp"
#endif

namespace radio {
namespace {

struct Backend {
    const char* name;
    IDevicePtr (*create)(const DeviceConfig&);
};

constexpr Backend backends[] = {
#ifdef OPENISAC_RADIO_UHD
    {"uhd", make_uhd_device},
#endif
#ifdef OPENISAC_RADIO_SIM
    {"sim", make_sim_device},
#endif
#ifdef OPENISAC_RADIO_XR1710G
    {"xr1710g", make_xr1710g_device},
#endif
#ifdef OPENISAC_RADIO_OMNISDR
    {"omnisdr", make_omnisdr_device},
#endif
};

const Backend& find_backend(const std::string& name) {
    for (const auto& backend : backends) {
        if (name == backend.name)
            return backend;
    }
    std::string available;
    for (const auto& backend : backends) {
        if (!available.empty())
            available += ", ";
        available += backend.name;
    }
    throw std::invalid_argument("Radio backend '" + name + "' unavailable in this build. Built backends: " +
                                available + ". Configure OPENISAC_RADIO_BACKENDS to select drivers.");
}

struct RegistryEntry {
    std::weak_ptr<IDevice> device;
    // Keep UHD and SIM devices alive across roles. Release USB devices with their last owner.
    IDevicePtr keep_alive;
    std::string clock_source;
    std::string time_source;
};

std::mutex& registry_mutex() {
    static std::mutex m;
    return m;
}
std::map<std::string, RegistryEntry>& registry() {
    static std::map<std::string, RegistryEntry> r;
    return r;
}

} // namespace

IDevicePtr make_device(const DeviceConfig& cfg) {
    const auto& backend = find_backend(cfg.backend);
    // Each XR1710G reader owns its sample cursor.
    if (cfg.backend == "xr1710g")
        return backend.create(cfg);
    const bool is_sim = (cfg.backend == "sim");
    const std::string key = cfg.backend + "|" + (is_sim ? cfg.sim_session : cfg.device_args);

    std::lock_guard<std::mutex> lock(registry_mutex());
    auto& reg = registry();
    auto it = reg.find(key);
    if (auto shared = it == reg.end() ? IDevicePtr{} : it->second.device.lock()) {
        if (!is_sim) {
            const auto& e = it->second;
            if ((!cfg.clock_source.empty() && cfg.clock_source != e.clock_source) ||
                (!cfg.time_source.empty() && cfg.time_source != e.time_source)) {
                throw std::runtime_error(
                    "Clock/time source conflict on shared device (" + cfg.device_args +
                    "): existing clock='" + e.clock_source + "', requested clock='" + cfg.clock_source +
                    "', existing time='" + e.time_source + "', requested time='" + cfg.time_source +
                    "'. Use distinct device_args if different REF/PPS sources are required.");
            }
        }
        return shared;
    }

    auto dev = backend.create(cfg);
    reg.insert_or_assign(
        key, RegistryEntry{dev, cfg.backend == "omnisdr" ? nullptr : dev, cfg.clock_source, cfg.time_source});
    return dev;
}

} // namespace radio
